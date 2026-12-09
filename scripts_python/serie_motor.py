"""serie_motor.py - Ensayos M1-M3 del accionamiento con las ruedas en el aire.

M1: escalones de PWM +-20..+-255 (400 ms encendido, 400 ms en freno), 1 kHz
M2: rampas triangulares 0 -> +-200 -> 0 (5 s + 5 s), 3 por sentido, 200 Hz
M3: secuencia de validacion (escalera con inversiones), 2 veces, 500 Hz
Todo con decaimiento lento (decay 1). Archivos nuevos en simulacion/datos/T3/
con el nombre de la configuracion; no pisa ninguno existente.

Uso:  python scripts_python/serie_motor.py sinetapa
"""
import subprocess
import sys

cfg = sys.argv[1]
py = sys.executable
D = "simulacion/datos/T3"


def reg(nombre, *cmds):
    args = [py, "scripts_python/grabar_registro.py", "-o", f"{D}/{nombre}.csv"]
    for c in cmds:
        args += ["-c", c]
    r = subprocess.run(args, capture_output=True, text=True)
    ult = [l for l in r.stdout.splitlines() if l.startswith(("Guardado", "No se", "Ya existe"))]
    print(ult[-1][:100] if ult else r.stdout[-200:] + r.stderr[-300:])


print(f"=== M1: escalones ({cfg}) ===")
for p in (20, 30, 40, 60, 80, 100, 130, 160, 200, 255, -20, -30, -40, -60, -80, -100, -130, -160, -200, -255):
    n = f"m{-p}" if p < 0 else f"p{p}"
    reg(f"T3_esc_{cfg}_d1_{n}_01", "ts 1", "decay 1", f"escalon {p} {p} 400 400")
print(f"=== M2: rampas ({cfg}) ===")
for r in ("01", "02", "03"):
    reg(f"T3_rampa_{cfg}_decay1_adel_{r}", "ts 5", "decay 1", "rampa 200 5000 1000")
    reg(f"T3_rampa_{cfg}_decay1_atras_{r}", "ts 5", "decay 1", "rampa -200 5000 1000")
print(f"=== M3: secuencias ({cfg}) ===")
for r in ("01", "02"):
    reg(f"T3_seq_{cfg}_d1_{r}", "ts 2", "decay 1",
        "seq 300 0 60 120 200 120 -60 -150 -255 -100 0 40 -40 80 -80 160 0")
subprocess.run([py, "scripts_python/ble_cmd.py", "decay 0", "ts 5", "-e", "1"], capture_output=True)
print("Serie terminada.")
