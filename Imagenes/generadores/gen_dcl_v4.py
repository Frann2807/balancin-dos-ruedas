# -*- coding: utf-8 -*-
# Genera los DCL nuevos del informe v4 (P2, 4/12) en Imagenes/:
#   juego_dcl.ipe        contacto del juego (Delta, delta, e, k_c, c_c, F_c, tau_m)
#   colgado_dcl.ipe      robot colgado del eje (M6): pivote fijo, theta, G, M_p g, tau, b_piv
#   yaw_dcl.ipe          vista superior: d_w, F_L, F_R, psi, J_z,ef, c psi_d, M_d
#   lazos_control_v4.ipe lazo completo: referencia, observador, LQR, fv, yaw, PWM
# y agrega al chasis_dcl.ipe la aceleracion del eje y los ejes del sensor.
import math, os, re, subprocess, sys
D = r'C:\Users\Francisco Miranda\Desktop\ProyectoCyS\Imagenes'
IPE = (r'C:\Users\Francisco Miranda\AppData\Local\Microsoft\WinGet\Packages'
       r'\OtfriedCheong.Ipe_Microsoft.Winget.Source_8wekyb3d8bbwe\ipe-7.2.29\bin\ipetoipe.exe')
src = open(os.path.join(D, 'driver_dcl.ipe'), encoding='utf-8').read()
HEAD = src[:src.index('<ipestyle name="hoja">')] if '<ipestyle name="hoja">' in src else src[:src.index('<page>')]

class Dib:
    def __init__(s): s.o = []
    def path(s, pts, stroke='black', pen='heavier', closed=False, fill=None, arrow=None, rarrow=None, dash=None):
        a = f'<path stroke="{stroke}" pen="{pen}"'
        if fill: a += f' fill="{fill}"'
        if arrow: a += f' arrow="{arrow}"'
        if rarrow: a += f' rarrow="{rarrow}"'
        if dash: a += f' dash="{dash}"'
        a += '>\n' + f'{pts[0][0]:.2f} {pts[0][1]:.2f} m\n'
        for x, y in pts[1:]: a += f'{x:.2f} {y:.2f} l\n'
        if closed: a += 'h\n'
        s.o.append(a + '</path>')
    def flecha(s, p, q, stroke='black', pen='fat', doble=False):
        s.path([p, q], stroke=stroke, pen=pen, arrow='normal/normal', rarrow='normal/normal' if doble else None)
    def circ(s, x, y, r, pen='heavier', fill=None, stroke='black', dash=None):
        f = f' fill="{fill}"' if fill else ''
        d = f' dash="{dash}"' if dash else ''
        s.o.append(f'<path stroke="{stroke}" pen="{pen}"{f}{d}>\n{r} 0 0 {r} {x:.2f} {y:.2f} e\n</path>')
    def arco(s, x, y, r, a0, a1, stroke='black', pen='fat', flecha=True):
        # arco de a0 a a1 (grados, antihorario si a1 > a0), con flecha al final
        n = 24
        pts = [(x + r*math.cos(math.radians(a0 + (a1 - a0)*k/n)), y + r*math.sin(math.radians(a0 + (a1 - a0)*k/n))) for k in range(n + 1)]
        s.path(pts, stroke=stroke, pen=pen, arrow='normal/normal' if flecha else None)
    def texto(s, x, y, t, ha='center', va='center', size='normal', stroke='black'):
        t = t.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
        s.o.append(f'<text transformations="translations" pos="{x:.2f} {y:.2f}" stroke="{stroke}" '
                   f'type="label" halign="{ha}" valign="{va}" size="{size}">{t}</text>')
    def caja(s, x0, x1, yc, lineas, h=30, fill='white', size='small'):
        s.path([(x0, yc - h/2), (x1, yc - h/2), (x1, yc + h/2), (x0, yc + h/2)], closed=True, fill=fill)
        for k, l in enumerate(lineas):
            s.texto((x0 + x1)/2, yc + (len(lineas) - 1)*5.5 - 11*k, l, size=size)
    def resorte(s, x0, x1, y, n=6, a=6):
        pts = [(x0, y)]
        for k in range(1, 2*n):
            pts.append((x0 + (x1 - x0)*k/(2*n), y + (a if k % 2 else -a)))
        pts.append((x1, y))
        s.path(pts, pen='heavier')
    def guardar(s, nombre, ancho, alto):
        hoja = f'<ipestyle name="hoja">\n<layout paper="{ancho} {alto}" origin="0 0" frame="{ancho} {alto}"/>\n</ipestyle>\n'
        doc = HEAD + hoja + '<page>\n<layer name="alpha"/>\n<view layers="alpha" active="alpha"/>\n' + '\n'.join(s.o) + '\n</page>\n</ipe>\n'
        p = os.path.join(D, nombre + '.ipe')
        open(p, 'w', encoding='utf-8', newline='\n').write(doc)
        pdf(nombre)

def pdf(nombre):
    r = subprocess.run([IPE, '-pdf', os.path.join(D, nombre + '.ipe'), os.path.join(D, nombre + '.pdf')], capture_output=True, text=True)
    print(nombre, r.returncode, (r.stdout + r.stderr).strip().splitlines()[-1:] if r.returncode else 'ok')

GRIS = 'lightgray'

# ---------------- juego: contacto unilateral ----------------
j = Dib()
yb, ya = 55, 135                                   # alto de los dientes de la rueda
j.path([(40, yb), (60, yb), (60, ya), (40, ya)], closed=True, fill=GRIS)      # diente izq. de la rueda
j.path([(320, yb), (340, yb), (340, ya), (320, ya)], closed=True, fill=GRIS)  # diente der. de la rueda
# contactos: resorte y amortiguador en cada cara (solo empujan)
for (x0, x1, lado) in ((60, 95, 'izq'), (320, 285, 'der')):
    j.resorte(x0, x1, 112)
    xm = (x0 + x1)/2
    j.path([(x0, 80), (xm - 4, 80)], pen='heavier')
    j.path([(xm - 4, 70), (xm - 4, 90)], pen='heavier')                          # piston
    j.path([(xm + 10, 72), (xm - 8, 72), (xm - 8, 88), (xm + 10, 88)], pen='heavier')  # cilindro
    j.path([(xm + 10, 80), (x1, 80)], pen='heavier')
    j.path([(x1, 68), (x1, 124)], pen='fat')                                     # cara de contacto
j.texto(77, 126, '$k_c$', size='small'); j.texto(77, 62, '$c_c$', size='small')
j.texto(303, 126, '$k_c$', size='small'); j.texto(303, 62, '$c_c$', size='small')
# diente de la transmision, desplazado Delta del centro del hueco y apretando el contacto derecho
xc0 = 190.0                                   # centro del hueco
dmed = 70.0                                   # delta/2 en el dibujo: recorrido libre del centro
w = 40.0
xt = xc0 + dmed + 12                          # centro del diente: pasa 12 (e) el borde
j.path([(xt - w/2, 78), (xt + w/2, 78), (xt + w/2, 118), (xt - w/2, 118)], closed=True, fill='gray')
j.path([(xc0, 40), (xc0, 165)], pen='normal', dash='dashed')
j.texto(xc0, 172, 'centro del hueco', size='small')
# cotas
j.flecha((xc0, 150), (xc0 + dmed, 150), pen='normal', doble=True); j.texto(xc0 + dmed/2, 158, '$\\delta/2$', size='small')
j.path([(xc0 + dmed, 145), (xc0 + dmed, 155)], pen='normal')
j.flecha((xc0, 140), (xt, 140), pen='normal'); j.texto(xc0 + 25, 132, '$\\Delta=\\alpha-\\beta$', size='small', ha='left')
j.flecha((xt + w/2 - 12, 125), (xt + w/2, 125), pen='normal', doble=True); j.texto(xt + w/2 - 6, 132, '$e$', size='small')
# fuerza de contacto sobre el diente y par sobre la rueda
j.flecha((xt - w/2, 98), (xt - w/2 - 35, 98), stroke='red'); j.texto(xt - w/2 - 38, 98, '$F_c$', ha='right', stroke='red')
j.texto(50, 40, 'diente de la rueda ($\\alpha$)', size='small', ha='left')
j.texto(xt, 66, 'diente de la salida ($\\beta$)', size='small')
j.texto(190, 22, '$e>0$: contacto, $F_c=k_c e+c_c\\dot\\Delta$ (solo empuja); $|\\Delta|\\le\\delta/2$: hueco, $F_c=0$; $\\tau_m$: par sobre la rueda', size='small')
j.guardar('juego_dcl', 390, 185)

# ---------------- colgado del eje (M6) ----------------
c = Dib()
Ox, Oy = 200.0, 200.0
# soporte fijo
c.path([(150, 222), (250, 222)], pen='fat')
for k in range(9):
    c.path([(155 + 11*k, 222), (163 + 11*k, 232)], pen='normal')
c.path([(Ox, 222), (Ox, Oy)], pen='heavier')
# vertical hacia arriba (referencia de theta) y hacia abajo
c.path([(Ox, Oy - 150), (Ox, Oy + 18)], pen='normal', dash='dashed')
# cuerpo colgando, girado 12 grados respecto de la vertical hacia abajo
phi = math.radians(-90 + 12)
ux, uy = math.cos(phi), math.sin(phi)
nx, ny = -uy, ux
L, a = 130.0, 11.0
pts = [(Ox + nx*a, Oy + ny*a), (Ox + nx*a + ux*L, Oy + ny*a + uy*L), (Ox - nx*a + ux*L, Oy - ny*a + uy*L), (Ox - nx*a, Oy - ny*a)]
c.path(pts, closed=True, fill=GRIS)
Gx, Gy = Ox + ux*70, Oy + uy*70
c.circ(Gx, Gy, 3, fill='black'); c.texto(Gx + 10, Gy + 6, '$G$', ha='left')
c.texto(Gx + 14, Gy - 10, '$M_p,\\ J_p$', size='small', ha='left')
c.flecha((Gx, Gy), (Gx, Gy - 45), stroke='red'); c.texto(Gx + 5, Gy - 45, '$M_p g$', ha='left', stroke='red')
# l_p
c.flecha((Ox - nx*22, Oy - ny*22), (Gx - nx*22, Gy - ny*22), pen='normal', doble=True)
c.texto((Ox + Gx)/2 - nx*32, (Oy + Gy)/2 - ny*32, '$l_p$', size='small')
# theta medido desde la vertical hacia arriba (casi 180 grados)
c.arco(Ox, Oy, 28, 90, 90 + 180 + 12 - 0.0, pen='heavier')
c.texto(Ox - 40, Oy + 18, '$\\theta$')
# pivote: reacciones, par de la transmision y rozamiento del eje
c.circ(Ox, Oy, 3, fill='black'); c.texto(Ox + 9, Oy + 9, '$O$', ha='left')
c.flecha((Ox + 60, Oy), (Ox + 6, Oy)); c.texto(Ox + 64, Oy, '$R_x$', ha='left')
c.flecha((Ox + 2, Oy - 0), (Ox + 2, Oy + 0.01))
c.flecha((Ox + 40, Oy + 40), (Ox + 40, Oy + 8)); c.texto(Ox + 46, Oy + 40, '$R_y$', ha='left')
c.arco(Ox, Oy, 44, 200, 250, stroke='orange'); c.texto(Ox - 52, Oy - 30, '$\\tau$', stroke='orange')
c.arco(Ox, Oy, 54, -20, 30, stroke='blue'); c.texto(Ox + 62, Oy + 32, '$b_{piv}\\dot\\theta$', ha='left', stroke='blue', size='small')
# ruedas en el aire alrededor del eje
c.circ(Ox, Oy, 18, pen='normal', dash='dashed')
c.texto(Ox - 70, Oy + 28, 'ruedas en el aire: $J_w$, $\\varphi$', size='small', ha='right')
c.texto(200, 20, 'Colgado del eje (M6): $O$ fijo; $R_x$ y $R_y$ no hacen momento respecto de $O$', size='small')
c.guardar('colgado_dcl', 400, 250)

# ---------------- yaw: vista superior ----------------
y = Dib()
Cx, Cy = 200.0, 140.0
psi = math.radians(18)
fx, fy = -math.sin(psi), math.cos(psi)        # direccion de avance (x_b) girada psi
lx, ly = -fx*0 + math.cos(psi + math.pi), math.sin(psi + math.pi)   # hacia la rueda L (izquierda)
lx, ly = -math.cos(psi), -math.sin(psi)
dw = 150.0
def P(u, v):  # u: hacia la derecha (rueda R), v: hacia adelante
    return (Cx - lx*u + fx*v, Cy - ly*u + fy*v)
# cuerpo (placa) y ruedas
y.path([P(-60, -14), P(60, -14), P(60, 14), P(-60, 14)], closed=True, fill=GRIS)
for u, nom in ((-dw/2, 'L'), (dw/2, 'R')):
    y.path([P(u - 6, -26), P(u + 6, -26), P(u + 6, 26), P(u - 6, 26)], closed=True, fill='gray')
    q = P(u + (-16 if u < 0 else 16), -30); y.texto(q[0], q[1], nom, size='small')
# eje de las ruedas y d_w
y.path([P(-dw/2, 0), P(dw/2, 0)], pen='normal', dash='dashed')
a1, a2 = P(-dw/2, -44), P(dw/2, -44)
y.flecha(a1, a2, pen='normal', doble=True); q = P(0, -54); y.texto(q[0], q[1], '$d_w$', size='small')
# fuerzas de traccion de cada rueda (hacia adelante)
for u, Lf, nom in ((-dw/2, 34, '$F_L$'), (dw/2, 58, '$F_R$')):
    p0 = P(u, 26); p1 = P(u, 26 + Lf)
    y.flecha(p0, p1, stroke='red'); y.texto(p1[0] + 4, p1[1] + 6, nom, stroke='red', ha='left')
# direccion de avance y angulo psi
pf = P(0, 95); y.flecha((Cx, Cy), pf, pen='heavier'); y.texto(pf[0] - 4, pf[1] + 8, '$x_b$ (avance)', size='small')
y.path([(Cx, Cy), (Cx, Cy + 110)], pen='normal', dash='dashed'); y.texto(Cx + 4, Cy + 116, 'rumbo de referencia', size='small', ha='left')
y.arco(Cx, Cy, 70, 90, 90 + 18); y.texto(Cx - 18, Cy + 80, '$\\psi$')
# inercia y pares
y.circ(Cx, Cy, 3, fill='black'); y.texto(Cx + 8, Cy - 8, '$C$', ha='left', size='small')
y.arco(Cx, Cy, 24, -60, 40, stroke='blue'); y.texto(Cx + 28, Cy + 20, '$J_{z}$', ha='left', stroke='blue', size='small')
y.arco(Cx, Cy, 34, 230, 170, stroke='orange'); y.texto(Cx - 44, Cy - 26, '$c\\,\\dot\\psi$', stroke='orange', size='small', ha='right')
y.arco(Cx, Cy, 44, 300, 345, stroke='purple'); y.texto(Cx + 36, Cy - 44, '$M_d$', stroke='purple', size='small', ha='left')
y.texto(200, 14, 'Vista superior: $J_{z,ef}\\ddot\\psi=\\frac{d_w}{2}(F_R-F_L)-c\\,\\dot\\psi+M_d$', size='small')
y.guardar('yaw_dcl', 400, 270)

# ---------------- lazo completo (v4) ----------------
z = Dib()
Y1, Y2 = 170.0, 80.0
z.caja(20, 100, Y1 + 45, ['Referencia', '(irx: $x_r, v_r$,', '$\\theta_r=a_r/g$)'], h=44)
z.caja(20, 100, Y1 - 25, ['Observador'])
z.circ(135, Y1, 8, fill='white'); z.texto(128, Y1 + 12, '$-$', size='small')
z.flecha((60, Y1 - 10), (60, Y1 - 10));
z.path([(100, Y1 - 25), (115, Y1 - 25), (115, Y1), (127, Y1)], arrow='normal/normal'); z.texto(108, Y1 - 33, '$\\hat{\\mathbf{x}}$', size='small')
z.path([(100, Y1 + 45), (135, Y1 + 45), (135, Y1 + 8)], arrow='normal/normal'); z.texto(140, Y1 + 30, '$\\mathbf{r}$', size='small', ha='left')
z.caja(160, 205, Y1, ['$-K$'])
z.flecha((143, Y1), (160, Y1)); z.texto(151, Y1 + 9, '$\\mathbf{e}$', size='small')
z.circ(225, Y1, 8, fill='white')
z.flecha((205, Y1), (217, Y1))
z.path([(100, Y1 + 55), (225, Y1 + 55), (225, Y1 + 8)], arrow='normal/normal'); z.texto(230, Y1 + 50, '$u_{ff}$', size='small', ha='left')
z.caja(250, 305, Y1, ['Filtro', '$f_v$'], h=34)
z.flecha((233, Y1), (250, Y1)); z.texto(241, Y1 + 9, '$v$', size='small')
# reparto L / R con el yaw
z.circ(335, Y1 + 20, 8, fill='white'); z.circ(335, Y1 - 20, 8, fill='white')
z.path([(305, Y1), (318, Y1), (318, Y1 + 20), (327, Y1 + 20)], arrow='normal/normal')
z.path([(318, Y1), (318, Y1 - 20), (327, Y1 - 20)], arrow='normal/normal')
z.texto(330, Y1 + 34, '$+$', size='small'); z.texto(330, Y1 - 34, '$-$', size='small')
z.caja(360, 430, Y1 + 20, ['$255\\,v_R/V_{bat}$'], h=22)
z.caja(360, 430, Y1 - 20, ['$255\\,v_L/V_{bat}$'], h=22)
z.flecha((343, Y1 + 20), (360, Y1 + 20)); z.flecha((343, Y1 - 20), (360, Y1 - 20))
z.caja(455, 535, Y1, ['Driver, motores,', 'cuerpo y ruedas'], h=60)
z.flecha((430, Y1 + 20), (455, Y1 + 20)); z.flecha((430, Y1 - 20), (455, Y1 - 20))
z.texto(442, Y1 + 28, 'PWM', size='tiny')
# mediciones al observador
z.path([(535, Y1), (560, Y1), (560, Y1 - 75), (60, Y1 - 75), (60, Y1 - 40)], arrow='normal/normal')
z.texto(565, Y1 - 40, '$n_L, n_R, \\omega_g$', size='small', ha='left')
# lazo de yaw
z.caja(380, 450, Y2 - 10, ['$\\psi=r_w(\\alpha_R-\\alpha_L)/d_w$'], h=22)
z.path([(560, Y1 - 75), (560, Y2 - 10), (450, Y2 - 10)], arrow='normal/normal')
z.circ(350, Y2 - 10, 8, fill='white'); z.texto(358, Y2 - 22, '$-$', size='small')
z.flecha((380, Y2 - 10), (358, Y2 - 10))
z.caja(250, 320, Y2 - 10, ['Giro', '(girar: $\\psi_r$)'], h=30)
z.flecha((320, Y2 - 10), (342, Y2 - 10))
z.caja(250, 320, Y2 + 35, ['PI de yaw'], h=24)
z.path([(350, Y2 - 2), (350, Y2 + 35), (320, Y2 + 35)], arrow='normal/normal')
z.path([(285, Y2 + 47), (285, Y2 + 62), (335, Y2 + 62), (335, Y1 - 28)], arrow='normal/normal')
z.texto(300, Y2 + 70, '$\\Delta u/2$', size='small')
z.texto(20, 20, 'Estimador $\\to$ error respecto de la referencia $\\to$ LQR $+$ prealimentación $\\to$ filtro $\\to$ reparto con el yaw $\\to$ PWM', size='small', ha='left')
z.guardar('lazos_control_v4', 640, 250)

# ---------------- chasis: agregados ----------------
p = os.path.join(D, 'chasis_dcl.ipe')
s = open(p, encoding='utf-8').read()
if 'aceleracion del eje' not in s:
    add = Dib()
    add.flecha((118, 104), (160, 104), stroke='teal'); add.texto(116, 104, '$\\ddot x$', ha='right', stroke='teal')
    add.texto(139, 94, 'aceleracion del eje', size='tiny', stroke='teal')
    add.texto(288, 232, '(sensor: $z$)', size='tiny', ha='left')
    add.texto(262, 303, '(sensor: $x$)', size='tiny', ha='left')
    s = s.replace('</page>', '\n'.join(add.o) + '\n</page>')
    open(p, 'w', encoding='utf-8', newline='\n').write(s)
pdf('chasis_dcl')
