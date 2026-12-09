"""Corre prueba_pd_modo3.cpp con el codigo del firmware (balance_F3.h) en DOBLE precision.

Para separar un error del algoritmo del redondeo de float: se copian los encabezados a una carpeta
temporal con float -> double y las constantes sin sufijo 'f', y se compila la misma prueba. Si el
algoritmo es el de control_D9_paso.m, el PWM coincide en todos los ciclos (en float quedan 1 o 2
ciclos aislados con 1 de diferencia por vector). Uso, desde la raiz del repo:
    python firmware/pruebas_pc/prueba_pd_modo3_doble.py
"""
import os, re, subprocess, sys, tempfile
raiz = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
fw = os.path.join(raiz, "firmware", "balancin")
d = tempfile.mkdtemp()
def sinf(t):
    return re.sub(r"([0-9])f\b", r"\1", t)
param = sinf(open(os.path.join(fw, "balance_F3_param.h"), encoding="utf-8").read())
bal = sinf(open(os.path.join(fw, "balance_F3.h"), encoding="utf-8").read())
for a, b in (("sinf(", "sin("), ("cosf(", "cos("), ("tanhf(", "tanh("), ("fabsf(", "fabs("), ("sqrtf(", "sqrt(")):
    bal = bal.replace(a, b)
bal = bal.replace("#include <math.h>", "#include <math.h>\n#define float double", 1)
open(os.path.join(d, "balance_F3_param.h"), "w", encoding="utf-8").write(param)
open(os.path.join(d, "balance_F3.h"), "w", encoding="utf-8").write(bal)
src = open(os.path.join(raiz, "firmware", "pruebas_pc", "prueba_pd_modo3.cpp"), encoding="utf-8").read()
src = src.replace('#include "balance_F3_param.h"', '#define float double\n#include "balance_F3_param.h"', 1)
open(os.path.join(d, "t.cpp"), "w", encoding="utf-8").write(src)
exe = os.path.join(d, "t.exe")
r = subprocess.run(["g++", "-std=c++17", "-O2", "-I", d, os.path.join(d, "t.cpp"), "-o", exe], capture_output=True, text=True)
if r.returncode:
    sys.exit(r.stderr)
dirv = os.path.join(raiz, "simulacion", "datos", "D9", "procesado", "P17")
out = subprocess.run([exe, dirv], capture_output=True, text=True).stdout
print(out)
sys.exit(0 if "RESULTADO: COINCIDE" in out else 1)
