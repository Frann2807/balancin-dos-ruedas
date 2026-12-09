"""t3_juego.py - Juego (backlash) de la transmision a partir de M4.

Ruedas bloqueadas sobre la mesa, cuerpo balanceado a mano, motores en rueda libre.
  theta: giro del cuerpo = integral de la tasa del giroscopo (w_rad_s)
  alpha: giro del motor referido a la salida = cuentas * 2 pi/28 / N
Con la transmision rigida alpha = s*theta, con s = +1 sin etapa y s = -1 con
etapa (la etapa 1:2 es un par de engranajes externos: invierte el sentido).
s se detecta con la correlacion entre alpha y theta.

Con juego, e = alpha - s*theta salta al invertir el sentido: el cuerpo recorre
el juego sin mover el motor. Metodo (30/11, D2):
  1. Se separa el registro en tramos con el signo de la velocidad del cuerpo
     (histeresis +-thr).
  2. En cada tramo se toma la mediana de e en la segunda mitad (transmision
     ya enganchada).
  3. Juego en la inversion k = |P_k - (P_{k-1} + P_{k+1})/2|. El promedio de
     los vecinos cancela la deriva lineal del giro integrado (sesgo del giroscopo).
Se informa la mediana y el rango intercuartil de todas las inversiones.

Correccion (D2, tarde del 30/11): la primera version usaba e = alpha + theta (signo de
"con etapa") tambien sin etapa, y la mediana global, sensible a la deriva.
Por eso daba 4,5-5,5 deg sin etapa; con este metodo da 2,7-2,9 deg.

Uso: python scripts_python/t3_juego.py simulacion/datos/T3/T3_juego_sinetapa_02.csv --N 20
     python scripts_python/t3_juego.py simulacion/datos/T3/T3_juego_conetapa_04.csv --N 40 --desde 2.5
"""
import argparse
import csv
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ap = argparse.ArgumentParser()
ap.add_argument("archivo")
ap.add_argument("--N", type=float, required=True)
ap.add_argument("--desde", type=float, default=0.0, help="descartar t < desde [s]")
ap.add_argument("--thr", type=float, default=0.3, help="umbral de velocidad del cuerpo [rad/s]")
a = ap.parse_args()
d = list(csv.DictReader(open(a.archivo, newline="", encoding="utf-8")))
c = lambda k: np.array([float(x[k]) for x in d])
t, w, pL, pR = c("t_s"), c("w_rad_s"), c("pL"), c("pR")
m = t >= a.desde
t, w, pL, pR = t[m], w[m], pL[m], pR[m]
th = np.concatenate([[0], np.cumsum((w[1:] + w[:-1]) / 2 * np.diff(t))])

# tramos por signo de la velocidad del cuerpo, con histeresis
st = np.zeros_like(w)
cur = 0
for i, x in enumerate(w):
    if x > a.thr:
        cur = 1
    elif x < -a.thr:
        cur = -1
    st[i] = cur
bordes = np.r_[0, np.flatnonzero(np.diff(st) != 0) + 1, len(st)]

fig, ax = plt.subplots(1, 3, figsize=(15, 4.5))
ax[0].plot(t, np.degrees(th), label="cuerpo (giro integrado)")
res = {}
for j, (lado, p) in enumerate((("L", pL), ("R", pR))):
    al = (p - p[0]) * 2 * np.pi / 28 / a.N
    s = np.sign(np.corrcoef(al, th)[0, 1])
    e = al - s * th
    P = []
    for i0, i1 in zip(bordes[:-1], bordes[1:]):
        if st[i0] == 0 or i1 - i0 < 50:
            continue
        seg = np.arange(i0, i1)
        k = seg[np.abs(w[seg]) > a.thr]
        k = k[len(k) // 2:]
        if len(k) >= 10:
            P.append(np.median(e[k]))
    P = np.array(P)
    J = np.degrees([abs(P[k] - (P[k - 1] + P[k + 1]) / 2) for k in range(1, len(P) - 1)])
    res[lado] = (np.median(J), np.percentile(J, 25), np.percentile(J, 75), len(J), s)
    ax[0].plot(t, np.degrees(s * al), label=f"motor {lado} / N (signo {s:+.0f})")
    ej = e - np.polyval(np.polyfit(t, e, 1), t)     # solo para el grafico: sin deriva
    sc = ax[1 + j].scatter(np.degrees(th), np.degrees(ej), c=np.sign(w), s=2, cmap="coolwarm")
    ax[1 + j].set_title(f"motor {lado}: juego = {np.median(J):.2f} deg (IQR {res[lado][1]:.2f}-{res[lado][2]:.2f}, {len(J)} inv.)")
    ax[1 + j].set_xlabel("giro del cuerpo [deg]")
    ax[1 + j].set_ylabel("alpha - s theta, sin deriva [deg]")
    ax[1 + j].grid(alpha=0.3)
ax[0].set_xlabel("t [s]"); ax[0].set_ylabel("[deg]"); ax[0].legend(); ax[0].grid(alpha=0.3)
fig.suptitle(os.path.basename(a.archivo) + f" (N = {a.N:.0f}; rojo: cuerpo +, azul: cuerpo -)")
fig.tight_layout()
out = os.path.join("simulacion", "datos", "T3", "procesado",
                   os.path.basename(a.archivo).replace(".csv", ".png"))
fig.savefig(out, dpi=110)
print(f"amplitud del cuerpo: {np.degrees(th.min()):.1f} a {np.degrees(th.max()):.1f} deg")
for lado, (jm, q1, q3, n, s) in res.items():
    print(f"motor {lado}: juego a la salida = {jm:.2f} deg (IQR {q1:.2f}-{q3:.2f}, {n} inversiones, signo {s:+.0f})")
print("figura:", out)
