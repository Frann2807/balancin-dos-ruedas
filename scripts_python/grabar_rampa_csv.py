import argparse
import serial
import sys
import time


def main():
    parser = argparse.ArgumentParser(
        description="Graba el CSV del ensayo RampaIdentificacion_Motor a un archivo.")
    parser.add_argument("puerto", help="Puerto serie, ej. COM5")
    parser.add_argument("-o", "--salida", default="rampa_motor.csv",
                        help="Archivo CSV de salida (default: rampa_motor.csv)")
    parser.add_argument("-b", "--baudios", type=int, default=9600)
    parser.add_argument("-t", "--timeout", type=float, default=60.0,
                        help="Timeout de espera de datos en segundos")
    args = parser.parse_args()

    try:
        ser = serial.Serial(args.puerto, args.baudios, timeout=1.0)
    except serial.SerialException as e:
        print(f"No se pudo abrir {args.puerto}: {e}")
        sys.exit(1)

    # Liberar DTR/RTS: al abrir el puerto la placa se resetea (DTR mueve EN).
    # Con las lineas liberadas el ESP corre y su BLE vuelve a publicar.
    try:
        ser.dtr = False
        ser.rts = False
    except Exception:
        pass

    time.sleep(3.0)
    ser.reset_input_buffer()

    with open(args.salida, "w", encoding="utf-8") as f:
        ultimo_dato = time.time()
        lineas = 0
        print(f"Grabando en {args.salida}... Ctrl+C para terminar")
        try:
            while True:
                linea = ser.readline()
                if linea:
                    linea = linea.decode("utf-8", errors="replace").strip()
                    if linea:
                        f.write(linea + "\n")
                        f.flush()
                        lineas += 1
                        ultimo_dato = time.time()
                        if lineas % 10 == 0:
                            print(f"  {lineas} lineas...", end="\r")
                        if "Fin de la curva" in linea or "ABORTO" in linea:
                            print(f"\nFin detectado por el sketch ({lineas} lineas).")
                            break
                else:
                    if time.time() - ultimo_dato > args.timeout:
                        print(f"\nTimeout: sin datos por {args.timeout}s. "
                              f"Fin de la rampa alcanzado ({lineas} lineas).")
                        break
        except KeyboardInterrupt:
            print(f"\nDetenido por el usuario ({lineas} lineas guardadas).")

    ser.close()
    print(f"CSV guardado: {args.salida}")


if __name__ == "__main__":
    main()
