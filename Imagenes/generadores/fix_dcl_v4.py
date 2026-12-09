# -*- coding: utf-8 -*-
# Correcciones de gen_dcl_v4.py: reemplaza las secciones de juego, colgado,
# yaw, lazos y chasis por versiones con mejor disposicion.
import math, os, sys
sys.path.insert(0, os.path.dirname(__file__))
exec(open(os.path.join(os.path.dirname(__file__), 'gen_dcl_v4.py'), encoding='utf-8').read().split('# ---------------- juego: contacto unilateral ----------------')[0])

# ---------------- juego ----------------
j = Dib()
yb, ya = 55, 135
j.path([(40, yb), (60, yb), (60, ya), (40, ya)], closed=True, fill=GRIS)
j.path([(330, yb), (350, yb), (350, ya), (330, ya)], closed=True, fill=GRIS)
for (x0, x1) in ((60, 95), (330, 295)):
    j.resorte(x0, x1, 112)
    xm = (x0 + x1)/2
    j.path([(x0, 80), (xm - 4, 80)], pen='heavier')
    j.path([(xm - 4, 70), (xm - 4, 90)], pen='heavier')
    j.path([(xm + 10, 72), (xm - 8, 72), (xm - 8, 88), (xm + 10, 88)], pen='heavier')
    j.path([(xm + 10, 80), (x1, 80)], pen='heavier')
    j.path([(x1, 66), (x1, 126)], pen='fat')
j.texto(77, 126, '$k_c$', size='small'); j.texto(77, 62, '$c_c$', size='small')
j.texto(313, 126, '$k_c$', size='small'); j.texto(313, 62, '$c_c$', size='small')
xc0, dmed, w = 195.0, 75.0, 40.0
xt = xc0 + dmed + 12
j.path([(xt - w/2, 80), (xt + w/2, 80), (xt + w/2, 116), (xt - w/2, 116)], closed=True, fill='gray')
j.path([(xc0, 30), (xc0, 168)], pen='normal', dash='dashed')
j.texto(xc0, 175, 'centro del hueco', size='small')
j.flecha((xc0, 155), (xc0 + dmed, 155), pen='normal', doble=True); j.texto(xc0 + dmed/2, 163, '$\\delta/2$', size='small')
j.path([(xc0 + dmed, 150), (xc0 + dmed, 160)], pen='normal')
j.flecha((xc0, 142), (xt, 142), pen='normal'); j.texto(xc0 + 4, 134, '$\\Delta=\\alpha-\\beta$', size='small', ha='left')
j.path([(xt + w/2 - 12, 120), (xt + w/2 - 12, 130)], pen='normal')
j.texto(xt + w/2 - 6, 134, '$e$', size='small')
j.flecha((xt - w/2, 98), (xt - w/2 - 40, 98), stroke='red'); j.texto(xt - w/2 - 44, 98, '$F_c$', ha='right', stroke='red')
j.texto(50, 44, 'diente de la rueda ($\\alpha$)', size='small', ha='left')
j.texto(xt, 46, 'diente de la salida ($\\beta$)', size='small')
j.texto(195, 24, 'hueco ($|\\Delta|\\le\\delta/2$): $F_c=0$; contacto ($e>0$): $F_c=k_c e+c_c\\dot\\Delta$, solo empuja', size='small')
j.texto(195, 10, '$\\tau_m$: par de la transmisión sobre la rueda, de signo opuesto a $F_c$', size='small')
j.guardar('juego_dcl', 390, 185)

# ---------------- colgado ----------------
c = Dib()
Ox, Oy = 200.0, 175.0
c.path([(160, 228), (240, 228)], pen='fat')
for k in range(7):
    c.path([(165 + 11*k, 228), (173 + 11*k, 238)], pen='normal')
c.path([(Ox, 228), (Ox, Oy)], pen='heavier')
c.path([(Ox, Oy - 150), (Ox, Oy + 45)], pen='normal', dash='dashed')
phi = math.radians(-90 + 12)
ux, uy = math.cos(phi), math.sin(phi); nx, ny = -uy, ux
L, a = 130.0, 11.0
c.path([(Ox + nx*a, Oy + ny*a), (Ox + nx*a + ux*L, Oy + ny*a + uy*L), (Ox - nx*a + ux*L, Oy - ny*a + uy*L), (Ox - nx*a, Oy - ny*a)],
       closed=True, fill=GRIS)
Gx, Gy = Ox + ux*70, Oy + uy*70
c.circ(Gx, Gy, 3, fill='black'); c.texto(Gx + 16, Gy + 4, '$G$', ha='left')
c.texto(Gx + 16, Gy - 10, '$M_p,\\ J_p$', size='small', ha='left')
c.flecha((Gx, Gy), (Gx, Gy - 45), stroke='red'); c.texto(Gx - 14, Gy - 40, '$M_p g$', ha='right', stroke='red')
c.flecha((Ox - nx*26, Oy - ny*26), (Gx - nx*26, Gy - ny*26), pen='normal', doble=True)
c.texto((Ox + Gx)/2 - nx*36, (Oy + Gy)/2 - ny*36, '$l_p$', size='small')
c.arco(Ox, Oy, 16, 90, 90 + 192, pen='heavier'); c.texto(Ox - 26, Oy + 10, '$\\theta$')
c.circ(Ox, Oy, 3, fill='black'); c.texto(Ox + 8, Oy - 10, '$O$', ha='left')
c.flecha((Ox + 75, Oy), (Ox + 6, Oy)); c.texto(Ox + 79, Oy, '$R_x$', ha='left')
c.flecha((Ox + 8, Oy + 4), (Ox + 8, Oy + 42)); c.texto(Ox + 13, Oy + 40, '$R_y$', ha='left')
c.arco(Ox, Oy, 40, 305, 345, stroke='orange'); c.texto(Ox + 50, Oy - 26, '$\\tau$', stroke='orange', ha='left')
c.arco(Ox, Oy, 52, 125, 170, stroke='blue'); c.texto(Ox - 56, Oy + 34, '$b_{piv}\\dot\\theta$', ha='right', stroke='blue', size='small')
c.circ(Ox, Oy, 24, pen='normal', dash='dashed')
c.texto(Ox + 90, Oy + 30, 'ruedas en el aire', size='small', ha='left')
c.texto(Ox + 90, Oy + 18, '($J_w$, ángulo $\\varphi$)', size='small', ha='left')
c.texto(200, 12, 'Colgado del eje (M6): $O$ fijo; $R_x$ y $R_y$ no hacen momento respecto de $O$', size='small')
c.guardar('colgado_dcl', 400, 250)

# ---------------- yaw ----------------
y = Dib()
Cx, Cy = 200.0, 140.0
psi = math.radians(18)
fx, fy = -math.sin(psi), math.cos(psi)
lx, ly = -math.cos(psi), -math.sin(psi)
dw = 150.0
def P(u, v): return (Cx - lx*u + fx*v, Cy - ly*u + fy*v)
y.path([P(-60, -14), P(60, -14), P(60, 14), P(-60, 14)], closed=True, fill=GRIS)
for u, nom in ((-dw/2, 'L'), (dw/2, 'R')):
    y.path([P(u - 6, -26), P(u + 6, -26), P(u + 6, 26), P(u - 6, 26)], closed=True, fill='gray')
    q = P(u + (-18 if u < 0 else 18), -32); y.texto(q[0], q[1], nom, size='small')
y.path([P(-dw/2, 0), P(dw/2, 0)], pen='normal', dash='dashed')
y.flecha(P(-dw/2, -46), P(dw/2, -46), pen='normal', doble=True); q = P(0, -57); y.texto(q[0], q[1], '$d_w$', size='small')
for u, Lf, nom in ((-dw/2, 34, '$F_L$'), (dw/2, 58, '$F_R$')):
    p0 = P(u, 26); p1 = P(u, 26 + Lf)
    y.flecha(p0, p1, stroke='red'); y.texto(p1[0] + 4, p1[1] + 6, nom, stroke='red', ha='left')
pf = P(0, 95); y.flecha((Cx, Cy), pf, pen='heavier'); y.texto(pf[0] - 4, pf[1] + 8, '$x_b$ (avance)', size='small')
y.path([(Cx, Cy), (Cx, Cy + 110)], pen='normal', dash='dashed'); y.texto(Cx + 4, Cy + 116, 'rumbo de referencia', size='small', ha='left')
y.arco(Cx, Cy, 70, 90, 108); y.texto(Cx - 18, Cy + 80, '$\\psi$')
y.circ(Cx, Cy, 3, fill='black'); y.texto(Cx + 6, Cy - 22, '$C$, $J_{z,ef}$', ha='left', size='small')
y.arco(Cx, Cy, 40, 60, 25, stroke='orange'); y.texto(Cx + 16, Cy + 52, '$c\\,\\dot\\psi$', stroke='orange', size='small')
y.arco(Cx, Cy, 34, 245, 290, stroke='purple'); y.texto(Cx - 30, Cy - 40, '$M_d$', stroke='purple', size='small', ha='right')
y.texto(200, 14, 'Vista superior: $J_{z,ef}\\ddot\\psi=\\frac{d_w}{2}(F_R-F_L)-c\\,\\dot\\psi+M_d$', size='small')
y.guardar('yaw_dcl', 400, 270)

# ---------------- lazos ----------------
z = Dib()
Y1, Y2 = 175.0, 75.0
z.caja(20, 110, Y1 + 48, ['Referencia (irx)', '$x_r,\\ v_r,\\ \\theta_r=a_r/g$', 'y $u_{ff}$'], h=44)
z.caja(20, 110, Y1 - 25, ['Observador'])
z.circ(140, Y1, 8, fill='white'); z.texto(131, Y1 - 12, '$-$', size='small')
z.path([(110, Y1 - 25), (122, Y1 - 25), (122, Y1), (132, Y1)], arrow='normal/normal'); z.texto(114, Y1 - 35, '$\\hat{\\mathbf{x}}$', size='small')
z.path([(110, Y1 + 48), (140, Y1 + 48), (140, Y1 + 8)], arrow='normal/normal'); z.texto(145, Y1 + 30, '$\\mathbf{r}$', size='small', ha='left')
z.caja(165, 205, Y1, ['$-K$'])
z.flecha((148, Y1), (165, Y1)); z.texto(156, Y1 + 9, '$\\mathbf{e}$', size='small')
z.circ(225, Y1, 8, fill='white')
z.flecha((205, Y1), (217, Y1))
z.path([(110, Y1 + 60), (225, Y1 + 60), (225, Y1 + 8)], arrow='normal/normal'); z.texto(230, Y1 + 52, '$u_{ff}$', size='small', ha='left')
z.caja(250, 300, Y1, ['Filtro $f_v$'], h=26)
z.flecha((233, Y1), (250, Y1)); z.texto(241, Y1 + 9, '$v$', size='small')
z.caja(320, 420, Y1, ['Reparto', '$v_R=v+\\Delta u/2$', '$v_L=v-\\Delta u/2$'], h=50)
z.flecha((300, Y1), (320, Y1))
z.caja(440, 505, Y1 + 15, ['$255\\,v_R/V_{bat}$'], h=20, size='tiny')
z.caja(440, 505, Y1 - 15, ['$255\\,v_L/V_{bat}$'], h=20, size='tiny')
z.flecha((420, Y1 + 15), (440, Y1 + 15)); z.flecha((420, Y1 - 15), (440, Y1 - 15))
z.caja(525, 600, Y1, ['Driver, motores,', 'cuerpo y ruedas'], h=56)
z.flecha((505, Y1 + 15), (525, Y1 + 15)); z.flecha((505, Y1 - 15), (525, Y1 - 15))
z.texto(515, Y1 + 32, 'PWM', size='tiny')
z.path([(600, Y1), (620, Y1), (620, Y1 - 70), (65, Y1 - 70), (65, Y1 - 40)], arrow='normal/normal')
z.texto(624, Y1 - 30, '$n_L, n_R,$', size='small', ha='left'); z.texto(624, Y1 - 42, '$\\omega_g$', size='small', ha='left')
z.caja(470, 590, Y2 - 5, ['$\\psi=r_w(\\alpha_R-\\alpha_L)/d_w$'], h=24)
z.path([(620, Y1 - 70), (620, Y2 - 5), (590, Y2 - 5)], arrow='normal/normal')
z.circ(440, Y2 - 5, 8, fill='white'); z.texto(450, Y2 - 18, '$-$', size='small')
z.flecha((470, Y2 - 5), (448, Y2 - 5))
z.caja(320, 410, Y2 - 5, ['Giro (girar):', '$\\psi_r$ cicloidal'], h=30)
z.flecha((410, Y2 - 5), (432, Y2 - 5))
z.caja(320, 410, Y2 + 38, ['PI de yaw'], h=22)
z.path([(440, Y2 + 3), (440, Y2 + 38), (410, Y2 + 38)], arrow='normal/normal')
z.path([(365, Y2 + 49), (365, Y1 - 25)], arrow='normal/normal'); z.texto(370, Y2 + 62, '$\\Delta u$', size='small', ha='left')
z.texto(20, 22, 'Estimador $\\to$ error respecto de la referencia $\\to$ LQR $+$ prealimentación $\\to$ filtro $f_v$ $\\to$ reparto con el yaw $\\to$ PWM de cada motor', size='small', ha='left')
z.guardar('lazos_control_v4', 660, 250)

# ---------------- chasis ----------------
p = os.path.join(D, 'chasis_dcl.ipe')
s = open(p, encoding='utf-8').read()
if 'aceleración del eje' not in s:
    add = Dib()
    add.flecha((112, 104), (158, 104), stroke='darkcyan'); add.texto(108, 104, '$\\ddot x$', ha='right', stroke='darkcyan')
    add.texto(135, 93, 'aceleración del eje', size='tiny', stroke='darkcyan')
    add.texto(290, 233, '(eje $z$ del sensor)', size='tiny', ha='left', stroke='blue')
    add.texto(262, 304, '(eje $x$ del sensor)', size='tiny', ha='left', stroke='blue')
    s = s.replace('</page>', '\n'.join(add.o) + '\n</page>')
    open(p, 'w', encoding='utf-8', newline='\n').write(s)
pdf('chasis_dcl')
