"""serie_pendulo.py - Serie de sueltas del ensayo D (pendulo fisico, T1).

Para cada suelta espera Enter, graba con grabar_ble.py y sigue. Cada suelta
va a un CSV nuevo (grabar_ble.py se niega a pisar uno que ya existe):
    simulacion/datos/T1/T1_pendulo_eje_<config>_NN.csv

Uso (desde la raiz del repo):
    python scripts_python/serie_pendulo.py conetapa
    python scripts_python/serie_pendulo.py sinetapa --desde 1 --hasta 5
"""
import argparse
import os
import subprocess
import sys

ap = argparse.ArgumentParser()
ap.add_argument("config", help="conetapa | sinetapa")
ap.add_argument("--desde", type=int, default=1)
ap.add_argument("--hasta", type=int, default=5)
ap.add_argument("-t", "--segundos", type=float, default=30)
a = ap.parse_args()
grabar = os.path.join(os.path.dirname(os.path.abspath(__file__)), "grabar_ble.py")

for k in range(a.desde, a.hasta + 1):
    arch = f"simulacion/datos/T1/T1_pendulo_eje_{a.config}_{k:02d}.csv"
    print(f"\n=== Suelta {k} de {a.hasta} ({arch}) ===")
    print("Colgalo quieto, inclinalo 5 a 10 grados y sostenelo.")
    input("Apreta Enter y solta el robot cuando aparezca 'Grabando'... ")
    subprocess.run([sys.executable, grabar, "-o", arch, "-t", str(a.segundos)])

print("\nSerie terminada.")
