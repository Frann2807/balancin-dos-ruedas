"""grabar_registro.py - Ensayos de T3 con el registro en RAM de balancin.ino.

Conecta a 'BalancinCyS', se suscribe al servicio TLM (datos) y al NUS
(mensajes), apaga la telemetria en vivo, manda los comandos del ensayo,
espera a que termine, pide 'volcar' y guarda el registro completo en un CSV
nuevo (no pisa datos crudos). Al final deja 'ts 5' y 'streamble 1'.

Ejemplos (desde la raiz del repo):
  escalon de PWM 150 en los dos motores, 500 ms encendido y 700 ms apagado,
  muestreando a 1 kHz:
    python scripts_python/grabar_registro.py -o simulacion/datos/T3/T3_escalon_150_01.csv ^
        -c "ts 1" -c "escalon 150 150 500 700"
  rampa triangular hasta PWM 120, 5 s de subida, 5 de bajada, 1 s apagado, a 5 ms:
    python scripts_python/grabar_registro.py -o simulacion/datos/T3/T3_rampa_01.csv ^
        -c "ts 5" -c "rampa 120 5000 1000"

  lazo PI de velocidad (M8, firmware F2): escalera de referencias de rueda
  (rad/s), 500 ms cada nivel, a 5 ms, con las ganancias D6 de N = 40 y la
  bateria medida (vbat):
    python scripts_python/grabar_registro.py -o simulacion/datos/M8/M8_N40_aire_01.csv ^
        -c "ts 5" -c "config 40" -c "vbat 7.55" -c "vseq 500 0 7.5 15 22.5 15 7.5 0 -7.5 -15 15 0"

Columnas: k, t_s (reloj del ESP, desde la primera muestra), pL, pR (cuentas
4x en el eje del motor), uL, uR (PWM aplicado), ang_deg, w_rad_s.
Con el firmware F2 (01/12) se agregan ref_rad_s (referencia del PI, rad/s de
RUEDA; 0 fuera de 'vseq') y wL_rad_s, wR_rad_s (velocidad de RUEDA estimada
por el firmware, diferencia de cuentas / Ts / N: la que usa el PI). Resolucion
0,01 rad/s. Si el firmware es anterior no aparecen.

Requisitos: pip install bleak
"""
import argparse
import asyncio
import csv
import os
import sys

from bleak import BleakClient, BleakScanner

NUS_RX = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"   # PC -> ESP
NUS_TX = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"   # ESP -> PC (mensajes)
TLM = "7a1b2c3d-4e5f-6a7b-8c9d-00000000d1d1"      # ESP -> PC (datos)


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-o", "--output", required=True)
    ap.add_argument("-c", "--cmd", action="append", default=[],
                    help="comando del ensayo (se repite; el ultimo suele ser escalon/rampa)")
    ap.add_argument("-n", "--name", default="BalancinCyS")
    ap.add_argument("--max", type=float, default=30.0, help="espera maxima del ensayo (s)")
    a = ap.parse_args()
    if os.path.exists(a.output):
        sys.exit(f"Ya existe '{a.output}'. Cada ensayo va a un CSV nuevo.")
    os.makedirs(os.path.dirname(a.output) or ".", exist_ok=True)

    dev = await BleakScanner.find_device_by_name(a.name, timeout=10.0)
    if dev is None:
        sys.exit(f"No se encontro '{a.name}'.")
    filas = {}
    st = {"fin_reg": asyncio.Event(), "fin_vol": asyncio.Event(), "n": None, "txt": ""}

    def on_msg(_h, data):
        st["txt"] += data.decode("utf-8", errors="replace")
        while "\n" in st["txt"]:
            linea, st["txt"] = st["txt"].split("\n", 1)
            if linea.strip():
                print("ESP:", linea.strip())
            if "REG FIN" in linea:   # tambien despues de 'VSEQ CORTADO' 
                st["fin_reg"].set()

    def on_tlm(_h, data):
        s = data.decode("utf-8", errors="replace").strip()
        if s.startswith("R:"):
            p = s[2:].split()
            filas[int(p[0])] = [int(x) for x in p[1:]]
        elif s.startswith("FIN:"):
            st["n"] = int(s[4:])
            st["fin_vol"].set()

    async with BleakClient(dev, winrt={"use_cached_services": False}) as cl:
        async def enviar(c):
            await cl.write_gatt_char(NUS_RX, (c + "\n").encode())
            await asyncio.sleep(0.15)

        await cl.start_notify(NUS_TX, on_msg)
        await cl.start_notify(TLM, on_tlm)
        await enviar("streamble 0")
        await asyncio.sleep(0.3)
        for c in a.cmd:
            print("PC: ", c)
            await enviar(c)
        try:
            await asyncio.wait_for(st["fin_reg"].wait(), a.max)
        except asyncio.TimeoutError:
            print("No llego 'REG FIN' (se pide el volcado igual).")
        for intento in range(3):
            st["fin_vol"].clear()
            await enviar("volcar")
            try:
                await asyncio.wait_for(st["fin_vol"].wait(), 60)
            except asyncio.TimeoutError:
                print("Volcado incompleto (timeout).")
            n = st["n"] or 0
            faltan = [k for k in range(n) if k not in filas]
            if n and not faltan:
                break
            print(f"Faltan {len(faltan)} de {n} muestras: se vuelve a volcar.")
        await enviar("ts 5")
        await enviar("streamble 1")

    n = st["n"] or 0
    if not filas:
        sys.exit("No llego ninguna muestra.")
    t0 = filas[min(filas)][0]
    with open(a.output, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        nuevo = all(len(v) >= 10 for v in filas.values())   # firmware F2
        cab = ["k", "t_s", "pL", "pR", "uL", "uR", "ang_deg", "w_rad_s"]
        if nuevo:
            cab += ["ref_rad_s", "wL_rad_s", "wR_rad_s"]
        w.writerow(cab)
        for k in sorted(filas):
            t, pL, pR, uL, uR, ang, wr = filas[k][:7]
            fila = [k, f"{((t - t0) % 2**32) / 1e6:.6f}", pL, pR, uL, uR,
                    f"{ang / 100:.2f}", f"{wr / 1000:.3f}"]
            if nuevo:
                ref, wl, wrr = filas[k][7:10]
                fila += [f"{ref / 100:.2f}", f"{wl / 100:.2f}", f"{wrr / 100:.2f}"]
            w.writerow(fila)
    ks = sorted(filas)
    print(f"Guardado {a.output}: {len(ks)} de {n} muestras, "
          f"{(filas[ks[-1]][0] - t0) / 1e6:.3f} s, "
          f"pL {filas[ks[0]][1]} -> {filas[ks[-1]][1]}, pR {filas[ks[0]][2]} -> {filas[ks[-1]][2]}")


if __name__ == "__main__":
    asyncio.run(main())
