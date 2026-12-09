"""serie_caidas.py - Ensayo M7: caidas libres desde la vertical (sin control).

Primero calibra el giro con el robot quieto. Despues, para cada caida,
espera Enter, arranca el registro en RAM (4 s, ts 2 ms, PWM 0) y avisa
cuando soltar. decay 1: motor frenado (en corto); decay 0: rueda libre.

Uso:  python scripts_python/serie_caidas.py conetapa
Archivos: simulacion/datos/T3/T3_caida_<config>_<freno|libre>_NN.csv
"""
import subprocess
import sys

cfg = sys.argv[1] if len(sys.argv) > 1 else "conetapa"
py = sys.executable
input("\nDeja el robot QUIETO apoyado sobre la mesa y apreta Enter para calibrar el giro... ")
subprocess.run([py, "scripts_python/ble_cmd.py", "calibrar", "-e", "2"])
serie = [("freno", 1, 1), ("freno", 1, 2), ("freno", 1, 3),
         ("libre", 0, 1), ("libre", 0, 2), ("libre", 0, 3)]
for modo, decay, k in serie:
    arch = f"simulacion/datos/T3/T3_caida_{cfg}_{modo}_{k:02d}.csv"
    print(f"\n=== Caida {modo} {k} (motor {'FRENADO' if decay else 'en RUEDA LIBRE'}) -> {arch}")
    input("Sostenelo vertical con un dedo y apreta Enter. SOLTALO cuando aparezca 'ESCALON en curso'... ")
    subprocess.run([py, "scripts_python/grabar_registro.py", "-o", arch,
                    "-c", "ts 2", "-c", f"decay {decay}", "-c", "escalon 0 0 4000 0"])
subprocess.run([py, "scripts_python/ble_cmd.py", "decay 0", "-e", "1"])
print("\nSerie terminada.")
