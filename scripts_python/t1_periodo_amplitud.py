"""t1_periodo_amplitud.py - Diagnostico del ensayo D (pendulo fisico, T1).

1) Periodo local en funcion de la amplitud: ventanas de 10 semiciclos
   (cruces por cero de la tasa del giro, interpolados). En un pendulo ideal
   T casi no depende de la amplitud (T = T0 (1 + th^2/16): +0,2 % a 10 deg).
2) Pendiente del angulo del acelerometro contra el angulo del giro
   (integrado): con pivote fijo, la IMU a una distancia h del eje ve
   th_acel - th_reposo = (1 - h/L) th, con L = I_O/(M l) (largo equivalente).

Uso:  python scripts_python/t1_periodo_amplitud.py simulacion/datos/T1/T1_pendulo_eje_*.csv
"""
import csv
import math
import sys

import numpy as np


def leer(ruta):
    d = list(csv.DictReader(open(ruta, newline="", encoding="utf-8")))
    t = np.array([float(x["t_ms"]) for x in d]) / 1000
    w = np.array([float(x["tasa_rad_s"]) for x in d])
    aa = np.radians(np.array([float(x["acel_crudo_deg"]) % 360 for x in d]))
    return t, w, aa


def periodo_vs_amplitud(t, w, n=10):
    y = w - np.median(w)
    s = np.sign(y)
    s[s == 0] = 1
    k = np.where(s[:-1] != s[1:])[0]
    tc = t[k] - y[k] * (t[k + 1] - t[k]) / (y[k + 1] - y[k])
    A = np.array([abs(y[k[j] + 1:k[j + 1] + 1]).max() for j in range(len(k) - 1)])
    ok = A > 0.15 * A.max()
    out = []
    for j in range(0, len(tc) - n - 1, n):
        if ok[j:j + n].all():
            Tl = 2 * (tc[j + n] - tc[j]) / n
            th = np.mean(A[j:j + n]) / (2 * math.pi / Tl)
            out.append((math.degrees(th), Tl))
    return out


def pendiente_acel(t, w, aa):
    i0 = int(np.argmax(np.abs(w) > 0.3))   # desde la suelta
    t, w, aa = t[i0:], w[i0:], aa[i0:]
    th = np.concatenate([[0], np.cumsum((w[1:] + w[:-1]) / 2 * np.diff(t))])
    B = np.c_[np.ones_like(t), t]          # quita deriva lineal (sesgo del giro)
    th = th - B @ np.linalg.lstsq(B, th, rcond=None)[0]
    c = np.linalg.lstsq(np.c_[th, B], aa, rcond=None)[0]
    return c[0], math.degrees(th.std() * math.sqrt(2))


for r in sys.argv[1:]:
    t, w, aa = leer(r)
    pa = periodo_vs_amplitud(t, w)
    m, amp = pendiente_acel(t, w, aa)
    print(r.replace("\\", "/").split("/")[-1])
    print("  amp[deg]:T[s] " + " ".join(f"{a:.1f}:{T:.4f}" for a, T in pa))
    print(f"  pendiente acel vs giro = {m:+.4f} (amplitud {amp:.1f} deg)")
