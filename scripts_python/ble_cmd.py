"""ble_cmd.py - Manda comandos al balancin por BLE (NUS) y muestra las respuestas.

Uso:  python scripts_python/ble_cmd.py "mostrar" "tilt" [-e 2]
  -e: segundos de espera para las respuestas despues del ultimo comando.
"""
import argparse
import asyncio
import sys

from bleak import BleakClient, BleakScanner

NUS_RX = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
NUS_TX = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmds", nargs="+")
    ap.add_argument("-e", "--espera", type=float, default=2.0)
    ap.add_argument("-n", "--name", default="BalancinCyS")
    a = ap.parse_args()
    dev = await BleakScanner.find_device_by_name(a.name, timeout=10.0)
    if dev is None:
        sys.exit(f"No se encontro '{a.name}'.")
    buf = {"s": ""}

    def on_msg(_h, data):
        buf["s"] += data.decode("utf-8", errors="replace")
        while "\n" in buf["s"]:
            l, buf["s"] = buf["s"].split("\n", 1)
            if l.strip():
                print("ESP:", l.strip())

    async with BleakClient(dev, winrt={"use_cached_services": False}) as cl:
        await cl.start_notify(NUS_TX, on_msg)
        for c in a.cmds:
            print("PC: ", c)
            await cl.write_gatt_char(NUS_RX, (c + "\n").encode())
            await asyncio.sleep(0.4)
        await asyncio.sleep(a.espera)


asyncio.run(main())
