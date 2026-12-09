"""t3_escalon.py - Constante de tiempo mecanica T_m de los motores (T3).

Registros de grabar_registro.py con 'escalon u u ton toff'.
Modelo de primer orden con friccion de Coulomb (motor reducido, L despreciable):
    T_m dw/dt = w_ss - w           (encendido; w_ss ya incluye la friccion)
    T_m dw/dt = -w - c T_m          (apagado con decay 1: motor en corto, freno
                                     electrico; c = tau_c/J_m, hasta w = 0)
    dw/dt = -c - w/T_f              (apagado con decay 0: rueda libre, sin
                                     corriente; T_f -> infinito si no hay viscoso)
Se ajusta la POSICION (cuentas), que es la integral de w: la cuantizacion del
encoder (28 cuentas por vuelta) pesa mucho menos que derivando.

Uso:
  python scripts_python/t3_escalon.py --vbat 7.61 simulacion/datos/T3/T3_escalon_*.csv
Figuras en simulacion/datos/T3/procesado/.
"""
import argparse
import csv
import os

import numpy as np
from scipy.optimize import least_squares

K2R = 2 * np.pi / 28.0     # cuentas -> rad (eje del motor)


def leer(r):
    d = list(csv.DictReader(open(r, newline="", encoding="utf-8")))
    c = lambda k: np.array([float(x[k]) for x in d])
    return c("t_s"), c("pL") * K2R, c("pR") * K2R, c("uL"), c("uR")


def pos_subida(p, tau):
    # theta(tau) = th0 + w_ss [tau - T (1 - e^{-tau/T})], tau = t - t0 (>= 0)
    th0, wss, T, t0 = p
    s = np.clip(tau - t0, 0, None)
    return th0 + wss * (s - T * (1 - np.exp(-s / T)))


def pos_freno(p, tau, w1):
    # w = (w1 + cT) e^{-s/T} - cT hasta w = 0; luego quieto
    th1, T, c = p
    ts = T * np.log(1 + w1 / (c * T)) if c > 1e-9 else 50 * T
    s = np.clip(tau, 0, ts)
    return th1 + (w1 + c * T) * T * (1 - np.exp(-s / T)) - c * T * s


def pos_libre(p, tau, w1):
    # w = w1 - c s (desaceleracion constante, Coulomb) hasta w = 0
    th1, c = p
    ts = w1 / c
    s = np.clip(tau, 0, ts)
    return th1 + w1 * s - 0.5 * c * s ** 2


def analizar(r, figdir):
    t, thL, thR, uL, uR = leer(r)
    libre = "decay0" in r
    res = {}
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(2, 2, figsize=(11, 6))
    for j, (lado, th, u) in enumerate((("L", thL, uL), ("R", thR, uR))):
        on = np.nonzero(u)[0]
        i0, i1 = on[0], on[-1] + 1             # encendido [i0, i1)
        th = th * np.sign(u[i0])               # sentido del escalon -> positivo
        ton = t[i0:i1] - t[i0]
        th_on = th[i0:i1]
        p0 = [th_on[0], (th_on[-1] - th_on[-50]) / (ton[-1] - ton[-50]), 0.03, 0.0]
        f = least_squares(lambda p: pos_subida(p, ton) - th_on, p0,
                          bounds=([-np.inf, 0, 1e-3, -0.01], [np.inf, 1e4, 1.0, 0.02]))
        th0, wss, T, t0 = f.x
        rms_on = np.sqrt(np.mean(f.fun ** 2))
        # apagado
        w1 = wss * (1 - np.exp(-(ton[-1] - t0) / T))
        toff = t[i1 - 1:] - t[i1 - 1]
        th_off = th[i1 - 1:]
        if libre:
            g = least_squares(lambda p: pos_libre(p, toff, w1) - th_off, [th_off[0], 1e3],
                              bounds=([-np.inf, 1.0], [np.inf, 1e6]))
            c = g.x[1]
            Tb = np.nan
            mod_off = pos_libre(g.x, toff, w1)
        else:
            g = least_squares(lambda p: pos_freno(p, toff, w1) - th_off, [th_off[0], T, 100.0],
                              bounds=([-np.inf, 1e-3, 0.0], [np.inf, 1.0, 1e5]))
            Tb, c = g.x[1], g.x[2]
            mod_off = pos_freno(g.x, toff, w1)
        rms_off = np.sqrt(np.mean(g.fun ** 2))
        res[lado] = dict(pwm=abs(u[i0]), wss=wss, T=T, t0=t0, Tb=Tb, c=c,
                         rms_on=rms_on, rms_off=rms_off)
        a = ax[0, j]
        a.plot(ton, th_on - th0, ".", ms=2, label="medido")
        a.plot(ton, pos_subida(f.x, ton) - th0, "k-", lw=1,
               label=f"1er orden: T_m = {1e3 * T:.1f} ms")
        a.set_title(f"motor {lado}: encendido (PWM {abs(u[i0]):.0f})")
        a.set_xlabel("t [s]"); a.set_ylabel("giro del motor [rad]"); a.legend(); a.grid(alpha=0.3)
        b = ax[1, j]
        b.plot(toff, th_off - th_off[0], ".", ms=2, label="medido")
        b.plot(toff, mod_off - th_off[0], "k-", lw=1,
               label=("libre: c = %.0f rad/s2" % c) if libre else
                     ("freno: T = %.1f ms, c = %.0f rad/s2" % (1e3 * Tb, c)))
        b.set_title(f"motor {lado}: apagado"); b.set_xlabel("t [s]")
        b.set_ylabel("giro del motor [rad]"); b.legend(); b.grid(alpha=0.3)
    fig.suptitle(os.path.basename(r))
    fig.tight_layout()
    os.makedirs(figdir, exist_ok=True)
    fig.savefig(os.path.join(figdir, os.path.basename(r).replace(".csv", ".png")), dpi=110)
    plt.close(fig)
    return res


ap = argparse.ArgumentParser()
ap.add_argument("archivos", nargs="+")
ap.add_argument("--vbat", type=float, required=True)
a = ap.parse_args()
figdir = os.path.join("simulacion", "datos", "T3", "procesado")
print(f"{'registro':46s} lado PWM  V[V]  w_ss[rad/s] T_m[ms] t0[ms] T_freno[ms] c[rad/s2] rms_on/off[rad]")
for r in a.archivos:
    try:
        res = analizar(r, figdir)
    except Exception as e:                     # p. ej. PWM bajo la zona muerta: no se mueve
        print(f"{os.path.basename(r):46s} sin ajuste ({e})")
        continue
    for lado, v in res.items():
        print(f"{os.path.basename(r):46s} {lado}  {v['pwm']:4.0f} {v['pwm'] * a.vbat / 255:5.2f}  "
              f"{v['wss']:8.1f}   {1e3 * v['T']:6.1f}  {1e3 * v['t0']:5.1f}   {1e3 * v['Tb']:7.1f}   "
              f"{v['c']:8.0f}   {v['rms_on']:.2f}/{v['rms_off']:.2f}")
