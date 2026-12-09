"""resumen_imu.py - Resumen rapido de un registro de grabar_ble.py (control
de calidad antes de seguir con el ensayo siguiente).

Uso:  python scripts_python/resumen_imu.py <csv> [<csv> ...]
Muestra: muestras, duracion, frecuencia, perdidas (por n), media y desvio
del angulo del acelerometro y de la tasa del giro, y el maximo de |tasa|
(un golpe o un movimiento se ve como un pico).
"""
import csv
import math
import sys


def resumen(ruta):
    with open(ruta, newline="", encoding="utf-8") as f:
        filas = list(csv.DictReader(f))
    t = [float(r["t_ms"]) / 1000 for r in filas]
    aa = [float(r["acel_crudo_deg"]) % 360 for r in filas]
    w = [float(r["tasa_rad_s"]) for r in filas]
    n = [int(r["n"]) for r in filas if r["n"]]
    dur = t[-1] - t[0]
    perd = (n[-1] - n[0] + 1 - len(n)) if n else float("nan")

    def ms(v):
        m = sum(v) / len(v)
        return m, math.sqrt(sum((x - m) ** 2 for x in v) / (len(v) - 1))

    ma, sa = ms(aa)
    mw, sw = ms(w)
    dts = sorted(t[i + 1] - t[i] for i in range(len(t) - 1))
    print(f"{ruta}\n  {len(t)} muestras, {dur:.2f} s, {(len(t)-1)/dur:.1f} Hz, "
          f"dt max {1000*dts[-1]:.1f} ms, perdidas {perd}")
    print(f"  acel: media {ma:.3f} deg, desvio {sa:.4f} deg | giro: media "
          f"{mw:.5f} rad/s, desvio {sw:.5f} rad/s, |max| {max(abs(x) for x in w):.4f}")


for r in sys.argv[1:]:
    resumen(r)
