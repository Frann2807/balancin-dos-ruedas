"""ensayo_jitter.py - Ensayo J (F3): cuanto afecta el BLE al periodo del lazo de control.

El ESP32-C3 tiene un solo nucleo: la pila BLE (host NimBLE, prioridad 21, y el
controlador, 23) y la tarea de control (prioridad 7, Ts = 5 ms) lo comparten.
El firmware F3 mide cada ciclo el periodo T entre despertares y el tiempo de
ejecucion; 'jitter' imprime la estadistica desde el 'jitter' anterior y la
reinicia. Este script recorre condiciones de telemetria en vivo, con el robot
en pausa (motores en 0 = freno, NO se mueven), y guarda una fila por condicion.

Condiciones (cada una --dur segundos, por defecto 30):
  conectado, sin telemetria (streamble 0)        <- referencia
  telemetria completa, tlmdiv 10, 4, 2, 1        (una linea de ~170 caracteres
                                                  cada tlmdiv vueltas de loop, ~20 ms)
  telemetria compacta (tlmfmt 1), tlmdiv 4 y 1
  con --prio P: repite la referencia y el peor caso con 'prio P'
  con --sin-conexion: se desconecta --dur s y lee la estadistica al reconectar

Uso (desde la raiz del repo, robot quieto y en pausa):
  python scripts_python/ensayo_jitter.py -o simulacion/datos/F4/J_jitter_01.csv
  python scripts_python/ensayo_jitter.py -o simulacion/datos/F4/J_jitter_02.csv --prio 22 --sin-conexion

Requisitos: pip install bleak
"""
import argparse
import asyncio
import csv
import os
import re
import sys
import time

from bleak import BleakClient, BleakScanner

NUS_RX = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
NUS_TX = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
TLM = "7a1b2c3d-4e5f-6a7b-8c9d-00000000d1d1"

PATRONES = {
    "n": r"JITTER n=(\d+)",
    "T_media_us": r"T: media ([\d.]+) us",
    "T_min_us": r"min (\d+),",
    "T_max_us": r"max (\d+), rms",
    "rms_us": r"rms\(T-Ts\) ([\d.]+) us",
    "atr05": r"atrasados >0,5ms (\d+)",
    "atr05_pct": r"atrasados >0,5ms \d+ \(([\d.]+) %\)",
    "atr1": r">1ms (\d+)",
    "perdidos": r"perdidos (\d+)",
    "adelantados": r"adelantados (\d+)",
    "ej_media_us": r"ejecucion: media ([\d.]+) us",
    "ej_max_us": r"ejecucion: media [\d.]+ us, max (\d+)",
    "ej_mitad": r"> Ts/2: (\d+)",
}


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-o", "--output", required=True)
    ap.add_argument("-n", "--name", default="BalancinCyS")
    ap.add_argument("--dur", type=float, default=30.0, help="segundos por condicion")
    ap.add_argument("--prio", type=int, default=0, help="repetir con esta prioridad de TaskControl")
    ap.add_argument("--sin-conexion", action="store_true")
    a = ap.parse_args()
    if os.path.exists(a.output):
        sys.exit(f"Ya existe '{a.output}'.")
    os.makedirs(os.path.dirname(a.output) or ".", exist_ok=True)
    dev = await BleakScanner.find_device_by_name(a.name, timeout=10.0)
    if dev is None:
        sys.exit(f"No se encontro '{a.name}'.")

    st = {"txt": "", "jit": [], "tlm": 0}

    def on_msg(_h, data):
        st["txt"] += data.decode("utf-8", errors="replace")
        while "\n" in st["txt"]:
            linea, st["txt"] = st["txt"].split("\n", 1)
            linea = linea.strip()
            if linea:
                print("ESP:", linea)
                st["jit"].append(linea)

    def on_tlm(_h, _data):
        st["tlm"] += 1

    filas = []

    async def medir(cl, nombre, cmds, prio):
        for c in cmds:
            await cl.write_gatt_char(NUS_RX, (c + "\n").encode())
            await asyncio.sleep(0.2)
        await asyncio.sleep(1.0)                       # que se asiente la condicion
        await cl.write_gatt_char(NUS_RX, b"jitter\n")  # reinicia la estadistica
        await asyncio.sleep(0.5)
        st["jit"].clear()
        st["tlm"] = 0
        t0 = time.time()
        await asyncio.sleep(a.dur)
        await cl.write_gatt_char(NUS_RX, b"jitter\n")
        await asyncio.sleep(1.5)
        dt = time.time() - t0
        txt = " ".join(l for l in st["jit"] if l.startswith(("JITTER", "T:", "atrasados", "ejecucion")))
        fila = {"condicion": nombre, "prio": prio, "comandos": "; ".join(cmds), "dur_s": round(dt, 1),
                "tlm_recibidas": st["tlm"], "tlm_por_s": round(st["tlm"] / dt, 1)}
        for k, p in PATRONES.items():
            m = re.search(p, txt)
            fila[k] = m.group(1) if m else ""
        filas.append(fila)
        print(f"== {nombre}: {fila}")

    async with BleakClient(dev, winrt={"use_cached_services": False}) as cl:
        await cl.start_notify(NUS_TX, on_msg)
        await cl.start_notify(TLM, on_tlm)
        for c in ("freno", "ts 5", "streamble 0", "tlmfmt 0", "prio 7"):
            await cl.write_gatt_char(NUS_RX, (c + "\n").encode())
            await asyncio.sleep(0.2)
        conds = [("sin telemetria", ["streamble 0"])]
        for d in (10, 4, 2, 1):
            conds.append((f"completa tlmdiv {d}", ["tlmfmt 0", f"tlmdiv {d}", "streamble 1"]))
        for d in (4, 1):
            conds.append((f"compacta tlmdiv {d}", ["tlmfmt 1", f"tlmdiv {d}", "streamble 1"]))
        for nombre, cmds in conds:
            await medir(cl, nombre, cmds, 7)
        if a.prio:
            await medir(cl, "sin telemetria", [f"prio {a.prio}", "streamble 0"], a.prio)
            await medir(cl, "completa tlmdiv 1", ["tlmfmt 0", "tlmdiv 1", "streamble 1"], a.prio)
        for c in ("streamble 0", "tlmfmt 0", "tlmdiv 4", "prio 7"):
            await cl.write_gatt_char(NUS_RX, (c + "\n").encode())
            await asyncio.sleep(0.2)
        if a.sin_conexion:
            await cl.write_gatt_char(NUS_RX, b"jitter\n")
            await asyncio.sleep(0.5)
    if a.sin_conexion:
        print(f"Desconectado {a.dur:.0f} s...")
        t0 = time.time()
        await asyncio.sleep(a.dur)
        dev = await BleakScanner.find_device_by_name(a.name, timeout=10.0)
        async with BleakClient(dev, winrt={"use_cached_services": False}) as cl:
            await cl.start_notify(NUS_TX, on_msg)
            st["jit"].clear()
            await cl.write_gatt_char(NUS_RX, b"jitter\n")
            await asyncio.sleep(1.5)
            dt = time.time() - t0
            txt = " ".join(l for l in st["jit"] if l.startswith(("JITTER", "T:", "atrasados", "ejecucion")))
            fila = {"condicion": "sin conexion (incluye la reconexion)", "prio": 7, "comandos": "",
                    "dur_s": round(dt, 1), "tlm_recibidas": 0, "tlm_por_s": 0}
            for k, p in PATRONES.items():
                m = re.search(p, txt)
                fila[k] = m.group(1) if m else ""
            filas.append(fila)
            print(f"== sin conexion: {fila}")

    with open(a.output, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(filas[0].keys()))
        w.writeheader()
        w.writerows(filas)
    print(f"Guardado {a.output} ({len(filas)} condiciones).")


if __name__ == "__main__":
    asyncio.run(main())
