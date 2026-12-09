"""intento_balance.py - Intento de balance automatizado (T3), sin cable.

Una sola conexion BLE hace todo: configura la telemetria, calibra el giro con
el robot QUIETO, arranca el control (se arma solo cuando |angulo| < angarr) y
graba la telemetria (~50 Hz) en un CSV nuevo. Desde el teclado de esta
terminal:
    Enter      marca el instante en que se SUELTA el robot (columna 'marca')
    a + Enter  'arranque' (re-arma despues de una caida)
    f + Enter  'freno'
    q + Enter  termina (manda 'freno' y vuelve a tlmdiv 4)
Los cambios de estado (PAUSA / ESPERA / ARM) y los mensajes del ESP se
muestran en pantalla.

Uso:
  python scripts_python/intento_balance.py -o simulacion/datos/T3/T3_balance_conetapa_01.csv
"""
import argparse
import asyncio
import csv
import os
import sys
import threading
import time

from bleak import BleakClient, BleakScanner

NUS_RX = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
NUS_TX = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
TLM = "7a1b2c3d-4e5f-6a7b-8c9d-00000000d1d1"
CAMPOS = ["t_ms", "estado", "A", "AA", "AG", "W", "X", "V", "XD", "P", "F",
          "PWML", "PWMR", "TC", "marca"]


def parse(line):
    line = line.strip()
    if "|" not in line or "A:" not in line:
        return None
    est, resto = line.split("|", 1)
    try:
        p = dict(x.split(":") for x in resto.split())
        return [est] + [p.get(k, "nan") for k in CAMPOS[2:14]]
    except ValueError:
        return None


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-o", "--output", required=True)
    ap.add_argument("-c", "--cmd", action="append", default=[],
                    help="comando extra antes de calibrar (ej: -c 'trim 1.5')")
    ap.add_argument("--quieto", type=float, default=5.0,
                    help="segundos de cuenta regresiva antes de calibrar")
    a = ap.parse_args()
    if os.path.exists(a.output):
        sys.exit(f"Ya existe '{a.output}'.")
    os.makedirs(os.path.dirname(a.output) or ".", exist_ok=True)

    cola = asyncio.Queue()
    loop = asyncio.get_running_loop()

    def teclado():
        for linea in sys.stdin:
            loop.call_soon_threadsafe(cola.put_nowait, linea.strip().lower())
    threading.Thread(target=teclado, daemon=True).start()

    dev = await BleakScanner.find_device_by_name("BalancinCyS", timeout=10.0)
    if dev is None:
        sys.exit("No se encontro 'BalancinCyS'.")
    st = {"txt": "", "est": None, "marca": 0, "n": 0}
    f = open(a.output, "w", newline="", encoding="utf-8")
    w = csv.writer(f)
    w.writerow(CAMPOS)
    t0 = time.time()

    def on_msg(_h, data):
        st["txt"] += data.decode("utf-8", errors="replace")
        while "\n" in st["txt"]:
            l, st["txt"] = st["txt"].split("\n", 1)
            if l.strip():
                print(f"[{time.time() - t0:6.1f} s] ESP: {l.strip()}")

    def on_tlm(_h, data):
        p = parse(data.decode("utf-8", errors="replace"))
        if p is None:
            return
        m = st["marca"]
        st["marca"] = 0
        w.writerow([round((time.time() - t0) * 1000, 1)] + p + [m])
        st["n"] += 1
        if p[0] != st["est"]:
            st["est"] = p[0]
            print(f"[{time.time() - t0:6.1f} s] estado: {p[0]}  (angulo {p[1]} deg)")

    async with BleakClient(dev, winrt={"use_cached_services": False}) as cl:
        async def enviar(c):
            print(f"[{time.time() - t0:6.1f} s] PC: {c}")
            await cl.write_gatt_char(NUS_RX, (c + "\n").encode())
            await asyncio.sleep(0.2)

        await cl.start_notify(NUS_TX, on_msg)
        await enviar("freno")
        for c in ["ts 5", "streamble 1", "tlmdiv 1"] + a.cmd:
            await enviar(c)
        await cl.start_notify(TLM, on_tlm)
        print(f"\nDeja el robot QUIETO (apoyado, sin tocarlo). Calibro el giro en {a.quieto:.0f} s...")
        for k in range(int(a.quieto), 0, -1):
            print(f"  {k}...")
            await asyncio.sleep(1)
        await enviar("calibrar")
        await asyncio.sleep(2.5)
        print("\nListo. Levantalo y sostenelo cerca de la vertical.")
        print("Cuando aparezca 'estado: ARM', espera 1 s, SOLTALO y apreta Enter.")
        print("(a = re-armar, f = freno, q = terminar)\n")
        await enviar("arranque")
        while True:
            k = await cola.get()
            if k == "":
                st["marca"] = 1
                print(f"[{time.time() - t0:6.1f} s] >>> MARCA: soltado")
            elif k == "a":
                await enviar("arranque")
            elif k == "f":
                await enviar("freno")
            elif k == "q":
                await enviar("freno")
                await enviar("tlmdiv 4")
                break
    f.close()
    print(f"Guardado {a.output}: {st['n']} muestras, {time.time() - t0:.0f} s")


if __name__ == "__main__":
    asyncio.run(main())
