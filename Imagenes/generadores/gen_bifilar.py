# -*- coding: utf-8 -*-
# Genera Imagenes/bifilar_dcl.ipe (6/12): ensayo del pendulo bifilar para J_z.
# Izquierda: vista de frente (hilos de largo L separados 2b, peso m g, tension
# de cada hilo). Derecha: vista superior girada psi, con la componente
# horizontal de la tension en cada hilo, que hace el par restaurador.
import math, os, sys
sys.path.insert(0, os.path.dirname(__file__))
from gen_lazos_cascada import Dib  # noqa: E402  (solo la clase; el modulo regenera lazos_cascada, sin efecto)

z = Dib()
# ---- vista de frente ----
X0, YT, L = 120, 250, 150
z.path([(40, YT), (200, YT)], pen='ultrafat')
for k in range(9):
    z.path([(45 + 18*k, YT), (55 + 18*k, YT + 8)], pen='normal')
b = 30
for s in (-1, 1):
    z.path([(X0 + s*b, YT), (X0 + s*b, YT - L)], pen='heavier')
# robot (placa con ruedas) colgado
z.path([(X0 - 55, YT - L), (X0 + 55, YT - L), (X0 + 55, YT - L - 60), (X0 - 55, YT - L - 60)], closed=True, fill='lightblue')
for s in (-1, 1):
    z.path([(X0 + s*62, YT - L - 40), (X0 + s*70, YT - L - 40), (X0 + s*70, YT - L - 75), (X0 + s*62, YT - L - 75)], closed=True, fill='lightgray')
z.circ(X0, YT - L - 30, 3)
z.texto(X0 + 8, YT - L - 24, '$G$', ha='left')
z.flecha((X0, YT - L - 30), (X0, YT - L - 80)); z.texto(X0 + 6, YT - L - 76, '$mg$', ha='left')
# tensiones
for s in (-1, 1):
    z.flecha((X0 + s*b, YT - L), (X0 + s*b, YT - L + 40))
    z.texto(X0 + s*b + s*6, YT - L + 32, '$mg/2$', ha='left' if s > 0 else 'right')
# cotas
z.path([(X0, YT - 40), (X0 + b, YT - 40)], arrow='normal/normal'); z.path([(X0, YT - 40), (X0 - b, YT - 40)], arrow='normal/normal')
z.texto(X0, YT - 32, '$2b$')
z.path([(X0 + b + 18, YT - L/2), (X0 + b + 18, YT)], arrow='normal/normal'); z.path([(X0 + b + 18, YT - L/2), (X0 + b + 18, YT - L)], arrow='normal/normal')
z.texto(X0 + b + 24, YT - L/2, '$L$', ha='left')
z.path([(X0, YT + 15), (X0, YT - L - 30)], pen='normal')
z.texto(X0, YT + 22, 'eje vertical')
z.texto(X0, 10, 'Vista de frente')
# ---- vista superior ----
CX, CY, E = 360, 140, 1.6
psi = math.radians(15)
def R(u, v):
    return (CX + E*(u*math.cos(psi) - v*math.sin(psi)), CY + E*(u*math.sin(psi) + v*math.cos(psi)))
z.path([(CX - 110, CY), (CX + 110, CY)], pen='normal')
z.path([R(-55, -15), R(55, -15), R(55, 15), R(-55, 15)], closed=True, fill='lightblue')
for s in (-1, 1):
    z.path([R(s*62, -18), R(s*70, -18), R(s*70, 18), R(s*62, 18)], closed=True, fill='lightgray')
z.circ(CX, CY, 3)
for s in (-1, 1):
    p = R(s*b, 0)
    q = (CX + E*s*b, CY)
    z.circ(q[0], q[1], 2.5)
    z.flecha(p, (p[0] + 3*(q[0] - p[0]), p[1] + 3*(q[1] - p[1])))
    z.circ(p[0], p[1], 2.5)
z.texto(CX + 60, CY - 32, '$\\frac{mg}{2}\\frac{b\\psi}{L}$ en cada hilo', ha='left')
n = 16
z.path([(CX + 125*math.cos(psi*k/n), CY + 125*math.sin(psi*k/n)) for k in range(n + 1)], pen='fat', arrow='normal/normal')
z.texto(CX + 130, CY + 18, '$\\psi$', ha='left')
z.texto(CX - 10, CY + 40, '$J_z$')
z.texto(CX, 10, 'Vista superior (girado $\\psi$)')
z.guardar('bifilar_dcl', 520, 285)
