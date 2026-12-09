"""ver_angulo.py - Muestra en vivo la inclinacion del cuerpo respecto de la
vertical real (CM sobre el eje), para acomodar patines o sostener el robot.

Usa el angulo del acelerometro que manda la telemetria (AA, sin filtro) y
el offset medido en T1 (ensayo E): colgado del eje, el acelerometro marco
168,3 deg en vez de 180 -> el robot esta en equilibrio cuando AA = -11,7 deg
(con etapa; sin etapa -10,1). Aproximado en +-1-2 deg (el firmware le resta
los offsets del acelerometro guardados en flash, que Test09 no restaba).

Uso:  python scripts_python/ver_angulo.py [--ref -11.7]     (Ctrl+C para salir)
"""
import argparse
import asyncio

from bleak import BleakClient, BleakScanner

NUS_RX = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
TLM = "7a1b2c3d-4e5f-6a7b-8c9d-00000000d1d1"


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ref", type=float, default=-11.7, help="AA [deg] con el CM sobre el eje")
    a = ap.parse_args()
    dev = await BleakScanner.find_device_by_name("BalancinCyS", timeout=10.0)
    if dev is None:
        raise SystemExit("No se encontro 'BalancinCyS'.")
    st = {"f": None, "n": 0}

    def on_tlm(_h, data):
        s = data.decode("utf-8", errors="replace")
        if "AA:" not in s:
            return
        try:
            aa = float(s.split("AA:")[1].split()[0])
        except ValueError:
            return
        st["f"] = aa if st["f"] is None else 0.8 * st["f"] + 0.2 * aa
        st["n"] += 1
        if st["n"] % 3 == 0:
            inc = st["f"] - a.ref
            barra = "#" * min(40, int(abs(inc)))
            lado = "adelante (+)" if inc > 0 else "atras (-)  "
            print(f"\rinclinacion respecto de la vertical: {inc:+6.1f} deg  {lado} {barra:<40s}", end="", flush=True)

    async with BleakClient(dev, winrt={"use_cached_services": False}) as cl:
        await cl.write_gatt_char(NUS_RX, b"streamble 1\n")
        await asyncio.sleep(0.2)
        await cl.write_gatt_char(NUS_RX, b"tlmdiv 4\n")
        await cl.start_notify(TLM, on_tlm)
        print("Ctrl+C para salir. 0 = CM justo sobre el eje.")
        while True:
            await asyncio.sleep(1)


try:
    asyncio.run(main())
except KeyboardInterrupt:
    print()
