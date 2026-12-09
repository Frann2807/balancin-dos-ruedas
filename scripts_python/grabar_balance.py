"""grabar_balance.py - Intento de balance (F4) con el registro en RAM de balancin.ino (F3).

Conecta a 'BalancinCyS', se suscribe al NUS (mensajes) y al servicio TLM
(datos), deja la telemetria en vivo apagada (o compacta y a baja tasa con
--vivo), manda los comandos (-c), opcionalmente 'arranque', y espera a que
el firmware cierre el registro del intento ("REG FIN": 1 s despues del
freno o de la caida, o con el registro lleno a los 20 s). Despues pide
'volcar', guarda el registro en un CSV NUEVO (no pisa datos crudos) y los
parametros del intento en <salida>_param.json. Si el volcado llego completo
manda 'regborrar' (el firmware no pisa un registro sin bajar).

Ejemplos (desde la raiz del repo):
  intento con el LQR y el observador (los comandos de config van antes):
    python scripts_python/grabar_balance.py -o simulacion/datos/F4/F4_lqr_obs_01.csv ^
        -c "config 20" -c "vbat 8.20" -c "ts 5" -c "modo 0" -c "est 1" --arranque
  con un perfil del firmware ('balancear n' tambien lo carga y arranca): 1 cascada (la final),
  2 PD con observador, 3 LQR directo B, 4 PD con Kalman (demo de caida). Hasta el 5/12 el 1 era el
  LQR y el 4 la cascada (tabla en anexo):
    python scripts_python/grabar_balance.py -o simulacion/datos/F4/F4_cascada_01.csv ^
        -c "vbat 8.20" -c "perfil 1" --arranque
  solo bajar un registro que ya esta en el robot:
    python scripts_python/grabar_balance.py -o simulacion/datos/F4/F4_lqr_obs_02.csv --solo-volcar

El robot NO se frena al terminar el registro si sigue balanceando (el control
sigue; solo el registro se lleno): atajarlo y mandar 'freno' (o --freno-al-fin).

Columnas del CSV: k, t_s (reloj del ESP desde la primera muestra), pL, pR
(cuentas crudas), ax_raw, az_raw, gy_raw (MPU en LSB, sin offsets: ver el
.json), uL, uR (PWM aplicado), v_cmd (modo 0: tension pedida en V, sentido
alpha; modo 2: referencia de rueda en rad/s), th_rad, thd_rad_s, x_m,
xd_m_s, b_rad_s (estado del observador), thK_rad (Kalman), tej_us (tiempo
de ejecucion del ciclo), dT_ms (periodo - Ts), armado, pausa, freno, est,
modo, atrasado.

Requisitos: pip install bleak
"""
import argparse
import asyncio
import csv
import json
import os
import struct
import sys
import time

from bleak import BleakClient, BleakScanner

NUS_RX = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"   # PC -> ESP
NUS_TX = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"   # ESP -> PC (mensajes)
TLM = "7a1b2c3d-4e5f-6a7b-8c9d-00000000d1d1"      # ESP -> PC (datos)
FMT = "<Iii12hHBb"                                # MuestraBal (40 B, little endian)
assert struct.calcsize(FMT) == 40


def num(v):
    try:
        return int(v)
    except ValueError:
        try:
            return float(v)
        except ValueError:
            return v


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-o", "--output", required=True)
    ap.add_argument("-c", "--cmd", action="append", default=[], help="comando previo (se repite)")
    ap.add_argument("-n", "--name", default="BalancinCyS")
    ap.add_argument("--arranque", action="store_true", help="manda 'arranque' despues de los comandos")
    ap.add_argument("--max", type=float, default=30.0,
                    help="espera maxima del 'REG FIN' contada desde el ARMADO (s; el registro dura 20 s + 1 s)")
    ap.add_argument("--espera-armado", type=float, default=300.0,
                    help="espera maxima del ARMADO despues de 'arranque' (s): enderezarlo con calma")
    ap.add_argument("--sin-freno", action="store_true",
                    help="no manda 'freno' antes de los comandos (por defecto lo manda: con el robot armado "
                         "el firmware rechaza el perfil y no graba un intento nuevo)")
    ap.add_argument("--vivo", type=int, default=0,
                    help="telemetria compacta en vivo con tlmdiv = N (0 = apagada, por defecto)")
    ap.add_argument("--solo-volcar", action="store_true", help="no manda nada: solo baja el registro")
    ap.add_argument("--freno-al-fin", action="store_true", help="manda 'freno' al cerrar el registro")
    ap.add_argument("--tras", action="append", default=[],
                    help="'segundos:comando': manda el comando esos segundos despues de ARMADO (se repite), p. ej. '5:irx 300'")
    a = ap.parse_args()
    base, _ = os.path.splitext(a.output)
    fjson = base + "_param.json"
    fvivo = base + "_vivo.csv"
    for f in (a.output, fjson):
        if os.path.exists(f):
            sys.exit(f"Ya existe '{f}'. Cada intento va a un archivo nuevo.")
    os.makedirs(os.path.dirname(a.output) or ".", exist_ok=True)

    dev = await BleakScanner.find_device_by_name(a.name, timeout=10.0)
    if dev is None:
        sys.exit(f"No se encontro '{a.name}'.")
    muestras = {}
    hdr = {}
    vivo = []
    st = {"fin_reg": asyncio.Event(), "fin_vol": asyncio.Event(), "armado": asyncio.Event(), "n": None, "txt": "",
          "t0": time.time(), "reg_ini": False, "reg_viejo": False}

    def on_msg(_h, data):
        st["txt"] += data.decode("utf-8", errors="replace")
        while "\n" in st["txt"]:
            linea, st["txt"] = st["txt"].split("\n", 1)
            if linea.strip():
                print("ESP:", linea.strip())
            if "REG FIN" in linea:
                st["fin_reg"].set()
            if "ARMADO" in linea:
                st["armado"].set()
            if "REG BALANCE: grabando" in linea:     # el firmware empezo un registro NUEVO
                st["reg_ini"] = True
            if "sin volcar" in linea and "NO se graba" in linea:
                st["reg_viejo"] = True

    def on_tlm(_h, data):
        if len(data) == 43 and data[0] == ord("B"):
            idx = data[1] | (data[2] << 8)
            muestras[idx] = struct.unpack(FMT, bytes(data[3:]))
            return
        s = data.decode("utf-8", errors="replace").strip()
        if s.startswith("H:"):
            for par in s[2:].split():
                if "=" in par:
                    k, v = par.split("=", 1)
                    hdr[k] = num(v)
        elif s.startswith("FIN:"):
            st["n"] = int(s[4:])
            st["fin_vol"].set()
        elif "|" in s and a.vivo:
            vivo.append((round(time.time() - st["t0"], 3), s))

    async with BleakClient(dev, winrt={"use_cached_services": False}) as cl:
        async def enviar(c):
            print("PC: ", c)
            await cl.write_gatt_char(NUS_RX, (c + "\n").encode())
            await asyncio.sleep(0.15)

        await cl.start_notify(NUS_TX, on_msg)
        await cl.start_notify(TLM, on_tlm)
        if not a.solo_volcar:
            if a.vivo > 0:
                await enviar("tlmfmt 1")
                await enviar(f"tlmdiv {a.vivo}")
                await enviar("streamble 1")
            else:
                await enviar("streamble 0")
            await asyncio.sleep(0.3)
            if not a.sin_freno:
                # 6/12: si el robot quedo armado del intento anterior (el registro se lleno a
                # los 20 s con el robot balanceando), el firmware rechaza el perfil, 'arranque'
                # no vuelve a armar y no graba nada: el volcado bajaba el registro VIEJO.
                await enviar("freno")
                await asyncio.sleep(0.3)
            for c in a.cmd:
                await enviar(c)
            await enviar("mostrar")
            if a.arranque:
                await enviar("arranque")
            async def programados():
                await st["armado"].wait()
                t_arm = time.time()
                for item in sorted(a.tras, key=lambda z: float(z.split(":", 1)[0])):
                    seg, c = item.split(":", 1)
                    await asyncio.sleep(max(0.0, float(seg) - (time.time() - t_arm)))
                    if not st["fin_reg"].is_set():
                        await enviar(c.strip())
            tarea_tras = asyncio.create_task(programados()) if a.tras else None
            # 6/12: primero el ARMADO (sin apuro: enderezarlo puede llevar tiempo) y despues
            # --max desde el armado. Antes --max se contaba desde 'arranque', y el tiempo que
            # tardaba en armar se le descontaba al registro (arranque15_01 cerro a los 13,2 s).
            if True:   # tambien con -c "balancear 4" (arranca sin --arranque)
                print(f"Esperando el ARMADO (hasta {a.espera_armado:.0f} s)...")
                try:
                    await asyncio.wait_for(st["armado"].wait(), a.espera_armado)
                except asyncio.TimeoutError:
                    print("No se armo.")
            print(f"Esperando el fin del registro (hasta {a.max:.0f} s desde el armado)...")
            try:
                await asyncio.wait_for(st["fin_reg"].wait(), a.max if st["armado"].is_set() else 1.0)
            except asyncio.TimeoutError:
                if st["reg_ini"]:
                    print("No llego 'REG FIN': se cierra el registro con 'regfin'.")
                    await enviar("regfin")
                    await asyncio.sleep(0.5)
            if tarea_tras:
                tarea_tras.cancel()
            if a.freno_al_fin:
                await enviar("freno")
            else:
                print("OJO: si el robot sigue balanceando, atajarlo y mandar 'freno'.")
            await enviar("streamble 0")
            if not st["reg_ini"]:
                # sin un registro nuevo, 'volcar' bajaria el del intento ANTERIOR (copias identicas)
                motivo = ("el firmware tiene un registro anterior sin bajar (regpend): bajarlo con --solo-volcar "
                          "o 'regborrar'") if st["reg_viejo"] else "no se armo o no empezo el registro"
                await enviar("tlmfmt 0")
                sys.exit(f"NO se grabo un intento nuevo ({motivo}). No se baja nada.")
        completo = False
        for intento in range(3):
            st["fin_vol"].clear()
            await enviar("volcar")
            try:
                await asyncio.wait_for(st["fin_vol"].wait(), 90)
            except asyncio.TimeoutError:
                print("Volcado incompleto (timeout).")
            n = st["n"] or 0
            faltan = [k for k in range(n) if k not in muestras]
            if n and not faltan and hdr:
                completo = True
                break
            print(f"Faltan {len(faltan)} de {n} muestras (encabezado: {len(hdr)} campos): se vuelve a volcar.")
        if completo:
            await enviar("regborrar")
        await enviar("tlmfmt 0")

    if not muestras:
        sys.exit("No llego ninguna muestra.")
    n = st["n"] or 0
    ks = sorted(muestras)
    t0 = muestras[ks[0]][0]
    with open(a.output, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["k", "t_s", "pL", "pR", "ax_raw", "az_raw", "gy_raw", "uL", "uR", "v_cmd",
                    "th_rad", "thd_rad_s", "x_m", "xd_m_s", "b_rad_s", "thK_rad", "tej_us", "dT_ms",
                    "armado", "pausa", "freno", "est", "modo", "atrasado"])
        modo = hdr.get("modo", 0)
        for k in ks:
            (t, pL, pR, ax, az, gy, uL, uR, v, th, thd, x, xd, b, thK, tej, fl, dT) = muestras[k]
            vc = v / 100.0 if modo in (2, 3) else v / 1000.0
            w.writerow([k, f"{((t - t0) % 2**32) / 1e6:.6f}", pL, pR, ax, az, gy, uL, uR, f"{vc:.3f}",
                        f"{th * 1e-4:.4f}", f"{thd * 1e-3:.3f}", f"{x * 1e-4:.4f}", f"{xd * 1e-4:.4f}",
                        f"{b * 1e-5:.5f}", f"{thK * 1e-4:.4f}", tej, f"{dT / 10:.1f}",
                        fl & 1, (fl >> 1) & 1, (fl >> 2) & 1, (fl >> 3) & 1, (fl >> 4) & 3, (fl >> 6) & 1])
    hdr["archivo"] = os.path.basename(a.output)
    hdr["muestras_recibidas"] = len(ks)
    hdr["muestras_firmware"] = n
    hdr["completo"] = completo
    hdr["v_cmd_unidad"] = "rad/s (r de la cascada y del PD + PI)" if hdr.get("modo", 0) in (2, 3) else "V"
    hdr["comandos"] = a.cmd
    hdr["tras_armado"] = a.tras
    hdr["fecha_pc"] = time.strftime("%Y-%m-%d %H:%M:%S")
    with open(fjson, "w", encoding="utf-8") as f:
        json.dump(hdr, f, indent=1, ensure_ascii=False)
    if vivo:
        with open(fvivo, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t_pc_s", "linea"])
            w.writerows(vivo)
    arm = [k for k in ks if muestras[k][16] & 1]
    print(f"Guardado {a.output}: {len(ks)} de {n} muestras, {(muestras[ks[-1]][0] - t0) / 1e6:.2f} s; "
          f"armado en {len(arm)} muestras; parametros en {fjson}" + ("" if completo else " (INCOMPLETO)"))


if __name__ == "__main__":
    asyncio.run(main())
