"""
grabar_telemetria.py - Receptor del servicio de TELEMETRIA del balancin
(gemelo digital). Se suscribe a la caracteristica solo-Notify TLM (que el
celular NO usa -> no se satura) y guarda el stream de estados completo.

La linea es la misma del dbg del firmware:
    ARM|A:.. AA:.. AG:.. W:.. X:.. V:.. XD:.. P:.. F:.. PWML:.. PWMR:.. TC:..

Uso:
    python grabar_telemetria.py -o simulacion/datos/telemetria.csv -t 60

Comandos opcionales por el servicio NUS (se mandan antes de grabar):
    -c "streamble 1" -c "tlmdiv 4"

Requisitos:  pip install bleak
"""
import argparse
import asyncio
import csv
import sys
import time

NUS_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
NUS_RX_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  # PC -> ESP
TLM_CHAR_UUID = "7a1b2c3d-4e5f-6a7b-8c9d-00000000d1d1"

CAMPOS = ["t_ms", "estado", "A", "AA", "AG", "W", "X", "V", "XD", "P", "F",
          "PWML", "PWMR", "TC"]

try:
    from bleak import BleakClient, BleakScanner
except ImportError:
    print("Falta la libreria 'bleak'. Instalala con:  pip install bleak")
    sys.exit(1)


def parse_line(line: str):
    """'ARM|A:.. AA:.. W:..' -> lista de valores o None."""
    line = line.strip()
    if "|" not in line or "A:" not in line:
        return None
    estado, resto = line.split("|", 1)
    try:
        parts = dict(p.split(":") for p in resto.split())
        return [estado, parts["A"], parts.get("AA", "nan"), parts.get("AG", "nan"),
                parts["W"], parts["X"], parts["V"], parts.get("XD", "nan"),
                parts.get("P", "nan"), parts.get("F", "nan"),
                parts.get("PWML", "nan"), parts.get("PWMR", "nan"),
                parts.get("TC", "nan")]
    except (ValueError, KeyError):
        return None


async def main():
    ap = argparse.ArgumentParser(description="Telemetria BLE del balancin.")
    ap.add_argument("-n", "--name", default="BalancinCyS", help="nombre BLE")
    ap.add_argument("-o", "--output", default="telemetria.csv", help="CSV de salida")
    ap.add_argument("-t", "--timeout", type=float, default=120.0,
                    help="segundos max (Ctrl+C corta antes)")
    ap.add_argument("-c", "--cmd", action="append", default=[],
                    help="comando NUS a enviar antes de grabar (ej: -c 'tlmdiv 4')")
    args = ap.parse_args()

    # los datos crudos no se pisan: cada ensayo va a un CSV nuevo
    import os
    if os.path.exists(args.output):
        print(f"Ya existe '{args.output}'. Usa otro nombre (cada ensayo va a un CSV nuevo).")
        sys.exit(1)

    print(f"Buscando '{args.name}' ...")
    device = await BleakScanner.find_device_by_name(args.name, timeout=10.0)
    if device is None:
        print(f"No se encontro '{args.name}'.")
        sys.exit(1)
    print(f"Encontrado: {device.name} ({device.address})")

    lines_written = 0
    for intento in range(3):
        try:
            async with BleakClient(device) as client:
                with open(args.output, "w", newline="", encoding="utf-8") as f:
                    writer = csv.writer(f)
                    writer.writerow(CAMPOS)
                    t0 = time.time()

                    def on_notify(_handle, data: bytearray):
                        nonlocal lines_written
                        text = data.decode("utf-8", errors="replace")
                        parsed = parse_line(text)
                        if parsed is None:
                            return
                        writer.writerow([round((time.time() - t0) * 1000, 1)] + parsed)
                        lines_written += 1

                    for c in args.cmd:
                        await client.write_gatt_char(NUS_RX_UUID, (c + "\n").encode())
                        print(f"Enviado: {c}")

                    print(f"Suscribiendo a la telemetria...")
                    await client.start_notify(TLM_CHAR_UUID, on_notify)

                    print(f"Grabando (max {args.timeout}s). Ctrl+C para cortar...")
                    try:
                        await asyncio.sleep(args.timeout)
                    except asyncio.CancelledError:
                        pass
                    finally:
                        await client.stop_notify(TLM_CHAR_UUID)
            break
        except Exception as e:
            print(f"Intento {intento + 1} fallo ({e}). Reintentando en 2 s...")
            await asyncio.sleep(2)
    else:
        print("No se pudo suscribir. Verifica que el ESP este encendido y con el")
        print("servicio TLM (balancin.ino con streamble 1).")
        sys.exit(1)

    print(f"Listo: {lines_written} muestras en {args.output}")


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nCortado por el usuario.")
