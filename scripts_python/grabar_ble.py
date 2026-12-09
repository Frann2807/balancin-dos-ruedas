"""
grabar_ble.py - Receptor de datos del Test09_PenduloBLE (o cualquier
firmware NUS) sin cable USB.

Conecta al dispositivo BLE, se suscribe a las notificaciones y guarda
cada linea en un CSV con timestamp. Envia comandos de configuracion
(-c), luego 'grabar', y 'parar' al terminar. Reintenta la conexion
3 veces (el WinRT a veces pierde la conexion al suscribir).

Uso:
    python grabar_ble.py -o simulacion/datos/diag_kalman.csv -t 30 ^
        -c "filtro 0" -c "qang 0.01" -c "qbias 0.003" -c "rk 0.2"

Requisitos:  pip install bleak
"""
import argparse
import os
import asyncio
import csv
import sys
import time

NUS_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
NUS_RX_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  # PC -> ESP
NUS_TX_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"  # ESP -> PC

try:
    from bleak import BleakClient, BleakScanner
except ImportError:
    print("Falta la libreria 'bleak'. Instalala con:  pip install bleak")
    sys.exit(1)


def parse_line(line: str):
    """'[N:n T:us] A:x AA:y W:z [WR:r] [GZ:w]' -> dict o None.

    Las lineas de estado (GRABANDO, TILT, --- FIN ---) se devuelven como
    None. N (numero de muestra) y T (micros del ESP) son opcionales para
    seguir leyendo el formato viejo."""
    line = line.strip()
    if "A:" not in line or "W:" not in line or line.startswith("TILT"):
        return None
    try:
        parts = dict(p.split(":", 1) for p in line.split() if ":" in p)
        return {"N": int(parts["N"]) if "N" in parts else None,
                "T": int(parts["T"]) if "T" in parts else None,
                "A": float(parts["A"]), "AA": float(parts.get("AA", "nan")),
                "W": float(parts["W"]), "GZ": float(parts.get("GZ", "nan"))}
    except (ValueError, KeyError):
        return None


async def main():
    ap = argparse.ArgumentParser(description="Recibe la data BLE del pendulo.")
    ap.add_argument("-n", "--name", default="PenduloBLE", help="nombre BLE del dispositivo")
    ap.add_argument("-o", "--output", default="diag_ble.csv", help="CSV de salida")
    ap.add_argument("-t", "--timeout", type=float, default=120.0,
                    help="segundos maximos de grabacion (Ctrl+C corta antes)")
    ap.add_argument("-c", "--cmd", action="append", default=[],
                    help="comando a enviar antes de grabar (se puede repetir, ej: -c 'filtro 0')")
    args = ap.parse_args()

    # los datos crudos no se pisan: cada ensayo va a un CSV nuevo
    if os.path.exists(args.output):
        print(f"Ya existe '{args.output}'. Usa otro nombre (cada ensayo va a un CSV nuevo).")
        sys.exit(1)

    print(f"Buscando '{args.name}' ...")
    device = await BleakScanner.find_device_by_name(args.name, timeout=10.0)
    if device is None:
        print(f"No se encontro '{args.name}'. Verifica que el ESP este encendido y publicando.")
        sys.exit(1)
    print(f"Encontrado: {device.name} ({device.address})")

    last_err = None
    lines_written = 0
    estado = {"T0": None, "N_ant": None, "perdidas": 0, "bg": None}
    for intento in range(3):
        estado.update({"T0": None, "N_ant": None, "perdidas": 0})
        try:
            # use_cached_services=False: Windows guarda la tabla GATT del
            # firmware anterior (BalancinCyS, mismo MAC) y suscribe a un
            # handle viejo -> "Unreachable". Asi la vuelve a leer del ESP.
            async with BleakClient(device, winrt={"use_cached_services": False}) as client:
                with open(args.output, "w", newline="", encoding="utf-8") as f:
                    writer = csv.writer(f)
                    # t_ms: reloj del ESP (T, micros) si viene; si no, el de la PC.
                    # t_pc_ms y n quedan para revisar jitter y perdidas.
                    writer.writerow(["t_ms", "angulo_deg", "acel_crudo_deg",
                                     "tasa_rad_s", "gz_dps", "n", "t_pc_ms"])
                    t0 = time.time()

                    def on_notify(_handle, data: bytearray):
                        nonlocal lines_written
                        text = data.decode("utf-8", errors="replace")
                        if "BG:" in text and "GRABANDO" in text:
                            estado["bg"] = text.strip()
                            print(text.strip())
                        p = parse_line(text)
                        if p is None:
                            return
                        t_pc = round((time.time() - t0) * 1000, 1)
                        if p["T"] is not None:
                            if estado["T0"] is None:
                                estado["T0"] = p["T"]
                            t_ms = round(((p["T"] - estado["T0"]) % 2**32) / 1000.0, 3)
                        else:
                            t_ms = t_pc
                        if p["N"] is not None:
                            if estado["N_ant"] is not None and p["N"] > estado["N_ant"] + 1:
                                estado["perdidas"] += p["N"] - estado["N_ant"] - 1
                            estado["N_ant"] = p["N"]
                        writer.writerow([t_ms, f"{p['A']:.3f}", f"{p['AA']:.3f}",
                                         f"{p['W']:.4f}", f"{p['GZ']:.2f}",
                                         "" if p["N"] is None else p["N"], t_pc])
                        lines_written += 1

                    await client.start_notify(NUS_TX_UUID, on_notify)

                    for c in args.cmd:
                        await client.write_gatt_char(NUS_RX_UUID, (c + "\n").encode())
                        print(f"Enviado: {c}")
                    print("Enviando 'grabar'...")
                    await client.write_gatt_char(NUS_RX_UUID, b"grabar\n")

                    print(f"Grabando (max {args.timeout}s). Ctrl+C para cortar...")
                    try:
                        await asyncio.sleep(args.timeout)
                    except asyncio.CancelledError:
                        pass
                    finally:
                        try:
                            await client.write_gatt_char(NUS_RX_UUID, b"parar\n")
                        except Exception:
                            pass
                        await client.stop_notify(NUS_TX_UUID)
            break
        except Exception as e:
            last_err = e
            print(f"Intento {intento + 1} fallo ({e}). Reintentando en 2 s...")
            await asyncio.sleep(2)
    else:
        print(f"No se pudo establecer la notificacion: {last_err!r}")
        # el CSV lo creo esta corrida y quedo sin muestras: se borra
        if lines_written == 0 and os.path.exists(args.output):
            os.remove(args.output)
            print(f"(se borro '{args.output}', que habia quedado vacio)")
        print("Consejo: quita 'PenduloBLE' de la configuracion Bluetooth de")
        print("Windows (Win+I -> Bluetooth -> quitar dispositivo) y acerca el ESP.")
        sys.exit(1)

    print(f"Listo: {lines_written} muestras en {args.output}")
    if estado["N_ant"] is not None:
        tot = lines_written + estado["perdidas"]
        print(f"Muestras perdidas en BLE: {estado['perdidas']} de {tot} "
              f"({100.0 * estado['perdidas'] / max(tot, 1):.1f} %)")
    if estado["bg"]:
        print(f"Bias del giro calibrado al arrancar: {estado['bg']}")


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nCortado por el usuario.")
