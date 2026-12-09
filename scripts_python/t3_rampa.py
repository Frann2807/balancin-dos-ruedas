"""t3_rampa.py - Zona muerta de los motores a partir de las rampas de T3.

Para cada registro (grabar_registro.py, comando 'rampa'):
  - velocidad del motor por diferencia de posicion en ventanas de 50 ms;
  - PWM de ARRANQUE: en la subida, primer instante en que la rueda supera
    el umbral de velocidad (vence la friccion estatica);
  - PWM de PARADA: en la bajada, ultimo instante sobre el umbral (friccion
    de Coulomb, ya en movimiento);
  - ajuste lineal w = K (V - V0) en la zona de movimiento (subida): V0 es
    la tension "de corte" equivalente (Coulomb) y K la ganancia de regimen.
Tension aplicada nominal: V = PWM/255 * V_bat.

Uso:
  python scripts_python/t3_rampa.py --vbat 7.61 simulacion/datos/T3/T3_rampa_*.csv
Guarda una figura por registro en simulacion/datos/T3/procesado/.
"""
import argparse
import csv
import os

import numpy as np

CUENTAS_REV = 28.0       # 7 pulsos x 4 (cuadratura) por vuelta del motor
UMBRAL = 30.0            # rad/s del motor (~1 vuelta cada 0,2 s): "se mueve"


def leer(r):
    d = list(csv.DictReader(open(r, newline="", encoding="utf-8")))
    c = lambda k: np.array([float(x[k]) for x in d])
    return c("t_s"), c("pL"), c("pR"), c("uL"), c("uR")


def velocidad(t, p, ventana=0.05):
    w = np.full_like(t, np.nan)
    for i in range(len(t)):
        j = np.searchsorted(t, t[i] + ventana)
        k = np.searchsorted(t, t[i] - ventana)
        if j < len(t) and k >= 0 and j > k:
            w[i] = (p[j] - p[k]) / (t[j] - t[k]) / CUENTAS_REV * 2 * np.pi
    return w


def analizar(r, vbat, figdir):
    t, pL, pR, uL, uR = leer(r)
    out = {}
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    for lado, p, u, a in (("L", pL, uL, ax[0]), ("R", pR, uR, ax[1])):
        s = np.sign(u[np.argmax(np.abs(u))])            # sentido de la rampa
        w = velocidad(t, p) * s
        ua = np.abs(u)
        ipk = int(np.argmax(ua))
        sub = np.arange(0, ipk)
        baj = np.arange(ipk, len(t))
        mov_s = sub[w[sub] > UMBRAL]
        mov_b = baj[w[baj] > UMBRAL]
        pwm_arr = ua[mov_s[0]] if len(mov_s) else np.nan
        pwm_par = ua[mov_b[-1]] if len(mov_b) else np.nan
        # ajuste lineal en la subida, con la rueda ya girando (w > 3 umbrales)
        k = sub[(w[sub] > 3 * UMBRAL) & np.isfinite(w[sub])]
        V = ua * vbat / 255
        K, b = np.polyfit(V[k], w[k], 1) if len(k) > 10 else (np.nan, np.nan)
        V0 = -b / K
        out[lado] = dict(pwm_arr=pwm_arr, V_arr=pwm_arr * vbat / 255,
                         pwm_par=pwm_par, V_par=pwm_par * vbat / 255,
                         K=K, V0=V0, wmax=np.nanmax(w))
        a.plot(V[sub], w[sub], ".", ms=2, label="subida")
        a.plot(V[baj], w[baj], ".", ms=2, label="bajada")
        if np.isfinite(K):
            vv = np.linspace(V0, V.max(), 10)
            a.plot(vv, K * (vv - V0), "k--", lw=1, label=f"ajuste: V0 = {V0:.2f} V")
        a.set_title(f"motor {lado}")
        a.set_xlabel(f"tension nominal PWM/255 x {vbat} V [V]")
        a.set_ylabel("velocidad del motor [rad/s] (en el sentido de la rampa)")
        a.grid(True, alpha=0.3)
        a.legend()
    fig.suptitle(os.path.basename(r))
    fig.tight_layout()
    os.makedirs(figdir, exist_ok=True)
    fig.savefig(os.path.join(figdir, os.path.basename(r).replace(".csv", ".png")), dpi=120)
    plt.close(fig)
    return out


ap = argparse.ArgumentParser()
ap.add_argument("archivos", nargs="+")
ap.add_argument("--vbat", type=float, required=True)
a = ap.parse_args()
figdir = os.path.join("simulacion", "datos", "T3", "procesado")
print(f"{'registro':44s} lado  PWM_arr V_arr  PWM_par V_par   K[rad/s/V] V0[V]  w_max")
for r in a.archivos:
    o = analizar(r, a.vbat, figdir)
    for lado, v in o.items():
        print(f"{os.path.basename(r):44s} {lado}   {v['pwm_arr']:6.0f} {v['V_arr']:5.2f}  "
              f"{v['pwm_par']:6.0f} {v['V_par']:5.2f}   {v['K']:8.1f}  {v['V0']:5.2f}  {v['wmax']:6.0f}")
