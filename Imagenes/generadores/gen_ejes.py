# -*- coding: utf-8 -*-
# Genera Imagenes/ejes_dcl.ipe: el robot simplificado desde la misma
# perspectiva que ejes_cad.png y ejes_foto.png, con los ejes del balancin
# (x, z_b), theta, alpha, psi, G con l_p, la IMU a h_imu y los ejes de la MPU.
# Proyeccion oblicua: x (avance, normal a la placa, hacia el observador) va
# abajo a la izquierda; y (eje de las ruedas) baja a la derecha; z, arriba.
# El sentido de +x sale del firmware: el eje z de la MPU, normal a la cara de
# los componentes, es el que el firmware toma como adelante (confirmado por
# Francisco el 4/12: el robot avanza hacia la cara de los componentes).
import math, os, subprocess, sys
D = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
src = open(os.path.join(D, 'driver_dcl.ipe'), encoding='utf-8').read()
HEAD = src[:src.index('<ipestyle name="hoja">')] if '<ipestyle name="hoja">' in src else src[:src.index('<page>')]
IPE = (r'C:\Users\Francisco Miranda\AppData\Local\Microsoft\WinGet\Packages'
       r'\OtfriedCheong.Ipe_Microsoft.Winget.Source_8wekyb3d8bbwe\ipe-7.2.29\bin\ipetoipe.exe')

o = []
def path(pts, stroke='black', pen='heavier', closed=False, fill=None, arrow=False, dash=None, opac=None):
    a = f'<path stroke="{stroke}" pen="{pen}"'
    if fill: a += f' fill="{fill}"'
    if arrow: a += ' arrow="normal/normal"'
    if dash: a += f' dash="{dash}"'
    a += '>\n' + f'{pts[0][0]:.2f} {pts[0][1]:.2f} m\n' + ''.join(f'{x:.2f} {y:.2f} l\n' for x, y in pts[1:])
    if closed: a += 'h\n'
    o.append(a + '</path>')
def texto(x, y, t, ha='center', va='center', size='small', stroke='black'):
    o.append(f'<text transformations="translations" pos="{x:.2f} {y:.2f}" stroke="{stroke}" '
             f'type="label" halign="{ha}" valign="{va}" size="{size}">{t}</text>')

K = 1.55                                 # px por mm
O = (175.0, 75.0)                      # eje de las ruedas, centro
ex, ey, ez = (-0.55, -0.32), (0.80, -0.30), (0.0, 1.0)
def P(X, Y, Z):
    return (O[0] + K*(X*ex[0] + Y*ey[0] + Z*ez[0]), O[1] + K*(X*ex[1] + Y*ey[1] + Z*ez[1]))
th = math.radians(10)                   # inclinacion del cuerpo hacia +x
def B(Y, Z):                            # punto de la placa (plano x = 0 del cuerpo)
    return P(Z*math.sin(th), Y, Z*math.cos(th))
rw, yw, ancho, alto, abajo = 16.5, 56.6, 46.0, 78.0, -14.0
h_imu, l_p = 56.6, 33.2

def rueda(Y, fill):
    pts = [P(rw*math.cos(t), Y, rw*math.sin(t)) for t in [2*math.pi*k/40 for k in range(40)]]
    path(pts, closed=True, fill=fill, pen='fat')
    pts = [P(0.55*rw*math.cos(t), Y, 0.55*rw*math.sin(t)) for t in [2*math.pi*k/40 for k in range(40)]]
    path(pts, closed=True, fill='red', pen='normal')

# piso
path([P(30, -90, -rw), P(30, 90, -rw)], pen='normal', stroke='gray')
path([P(-30, -90, -rw), P(-30, 90, -rw)], pen='normal', stroke='gray')
# rueda de atras (izquierda en la imagen), placa, rueda de adelante
rueda(-yw, 'gray')
path([P(0, -yw, 0), P(0, yw, 0)], pen='heavier', dash='dashed')
path([B(-ancho, abajo), B(ancho, abajo), B(ancho, alto), B(-ancho, alto)], closed=True, fill='darkgreen')
# bateria arriba y MPU (placa azul) a h_imu
path([B(-28, alto - 2), B(28, alto - 2), B(28, alto + 12), B(-28, alto + 12)], closed=True, fill='lightgray')
path([B(-9, h_imu - 7), B(9, h_imu - 7), B(9, h_imu + 7), B(-9, h_imu + 7)], closed=True, fill='blue')
rueda(yw, 'gray')
# vertical y eje del cuerpo
path([P(0, 0, 0), P(0, 0, alto + 30)], pen='normal', dash='dashed')
zb = B(0, alto + 28)
path([P(0, 0, 0), zb], pen='fat', arrow=True); texto(zb[0] - 6, zb[1] + 4, '$z_b$', ha='right', size='normal')
# theta entre la vertical y el cuerpo
arc = [P(0.0 + 95*math.sin(t), 0, 95*math.cos(t)) for t in [th*k/12 for k in range(13)]]
path(arc, pen='heavier', arrow=True); q = P(8, 0, 100); texto(q[0] + 14, q[1] + 4, '$\\theta$', ha='left', size='normal')
# x (avance) desde el eje
xa = P(40, 0, 0)
path([P(0, 0, 0), xa], pen='fat', arrow=True); texto(xa[0] - 4, xa[1] - 6, '$x$ (avance)', ha='right', size='normal')
# G y l_p
G = B(0, l_p)
o.append(f'<path stroke="black" pen="normal" fill="white">\n3 0 0 3 {G[0]:.2f} {G[1]:.2f} e\n</path>')
texto(G[0] + 6, G[1], '$G$', ha='left', size='normal', stroke='white')
a1, a2 = B(-ancho - 30, 0), B(-ancho - 30, l_p)
path([a1, a2], pen='normal', arrow=True); path([a2, a1], pen='normal', arrow=True)
texto(a1[0] - 4, (a1[1] + a2[1])/2, '$l_p$', ha='right')
b1, b2 = B(-ancho - 48, 0), B(-ancho - 48, h_imu)
path([b1, b2], pen='normal', arrow=True); path([b2, b1], pen='normal', arrow=True)
texto(b1[0] - 4, (b1[1] + b2[1])/2 + 14, '$h_{imu}$', ha='right')
# ejes de la MPU: x a lo largo del cuerpo, z normal a la placa (adelante), y = z x x
m = B(0, h_imu)
def flecha_mpu(d, nombre, dx, dy):
    q = (m[0] + d[0], m[1] + d[1])
    path([m, q], pen='heavier', stroke='blue', arrow=True); texto(q[0] + dx, q[1] + dy, nombre, stroke='blue')
up = B(4, h_imu + 20); flecha_mpu((up[0] - m[0], up[1] - m[1]), '$x$', 9, 0)
fw = P(22 + h_imu*math.sin(th), 0, h_imu*math.cos(th)); flecha_mpu((fw[0] - m[0], fw[1] - m[1]), '$z$', -6, -6)
sd = B(-22, h_imu); flecha_mpu((sd[0] - m[0], sd[1] - m[1]), '$y$', -6, 6)
texto(m[0] + 22, m[1] - 8, 'MPU', stroke='white', ha='left')
# alpha en la rueda de adelante (giro respecto del cuerpo)
c = P(0, yw, 0)
arc = [P(rw*1.35*math.cos(t), yw, rw*1.35*math.sin(t)) for t in [math.radians(110 + 70*k/12) for k in range(13)]]
path(arc, pen='heavier', stroke='darkorange', arrow=True)
q = P(rw*1.5*math.cos(math.radians(140)), yw, rw*1.5*math.sin(math.radians(140)))
texto(q[0], q[1] + 8, '$\\varphi$, $\\alpha$', stroke='darkorange')
# psi: giro alrededor de la vertical, arriba
cz = P(0, 0, alto + 42)
arc = [P(18*math.cos(t), 18*math.sin(t), alto + 42) for t in [math.radians(-60 + 300*k/30) for k in range(31)]]
path(arc, pen='heavier', stroke='purple', arrow=True); texto(cz[0] + 32, cz[1] + 6, '$\\psi$', stroke='purple', ha='left', size='normal')
# eje de las ruedas
q = P(0, yw + 18, 0); texto(q[0] + 4, q[1] - 6, 'eje de las ruedas ($r_w$)', ha='left')

hoja = '<ipestyle name="hoja">\n<layout paper="340 300" origin="0 0" frame="340 300"/>\n</ipestyle>\n'
doc = HEAD + hoja + '<page>\n<layer name="alpha"/>\n<view layers="alpha" active="alpha"/>\n' + '\n'.join(o) + '\n</page>\n</ipe>\n'
p = os.path.join(D, 'ejes_dcl.ipe')
open(p, 'w', encoding='utf-8', newline='\n').write(doc)
r = subprocess.run([IPE, '-pdf', p, os.path.join(D, 'ejes_dcl.pdf')], capture_output=True, text=True)
print('ejes_dcl', r.returncode, (r.stdout + r.stderr).strip().splitlines()[-1:] if r.returncode else 'ok')
