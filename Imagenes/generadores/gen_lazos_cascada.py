# -*- coding: utf-8 -*-
# Genera Imagenes/lazos_cascada.ipe (5/12): lazos del control final (modo 2,
# cascada): referencia de posicion, observador, -Ko, prealimentacion r_ff,
# reparto con el yaw, un PI de velocidad por rueda y el lazo de yaw.
# No toca lazos_control_v4.ipe (editado a mano). Mismo estilo que gen_dcl_v4.py.
import math, os, subprocess
D = r'C:\Users\Francisco Miranda\Desktop\ProyectoCyS\Imagenes'
IPE = (r'C:\Users\Francisco Miranda\AppData\Local\Microsoft\WinGet\Packages'
       r'\OtfriedCheong.Ipe_Microsoft.Winget.Source_8wekyb3d8bbwe\ipe-7.2.29\bin\ipetoipe.exe')
src = open(os.path.join(D, 'driver_dcl.ipe'), encoding='utf-8').read()
HEAD = src[:src.index('<ipestyle name="hoja">')] if '<ipestyle name="hoja">' in src else src[:src.index('<page>')]

class Dib:
    def __init__(s): s.o = []
    def path(s, pts, stroke='black', pen='heavier', closed=False, fill=None, arrow=None):
        a = f'<path stroke="{stroke}" pen="{pen}"'
        if fill: a += f' fill="{fill}"'
        if arrow: a += f' arrow="{arrow}"'
        a += '>\n' + f'{pts[0][0]:.2f} {pts[0][1]:.2f} m\n'
        for x, y in pts[1:]: a += f'{x:.2f} {y:.2f} l\n'
        if closed: a += 'h\n'
        s.o.append(a + '</path>')
    def flecha(s, p, q): s.path([p, q], pen='fat', arrow='normal/normal')
    def linea(s, pts): s.path(pts, arrow='normal/normal')
    def circ(s, x, y, r=8):
        s.o.append(f'<path stroke="black" pen="heavier" fill="white">\n{r} 0 0 {r} {x:.2f} {y:.2f} e\n</path>')
    def texto(s, x, y, t, ha='center', size='small'):
        t = t.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
        s.o.append(f'<text transformations="translations" pos="{x:.2f} {y:.2f}" stroke="black" '
                   f'type="label" halign="{ha}" valign="center" size="{size}">{t}</text>')
    def caja(s, x0, x1, yc, lineas, h=30):
        s.path([(x0, yc - h/2), (x1, yc - h/2), (x1, yc + h/2), (x0, yc + h/2)], closed=True, fill='white')
        for k, l in enumerate(lineas):
            s.texto((x0 + x1)/2, yc + (len(lineas) - 1)*5.5 - 11*k, l)
    def guardar(s, nombre, ancho, alto):
        hoja = f'<ipestyle name="hoja">\n<layout paper="{ancho} {alto}" origin="0 0" frame="{ancho} {alto}"/>\n</ipestyle>\n'
        doc = HEAD + hoja + '<page>\n<layer name="alpha"/>\n<view layers="alpha" active="alpha"/>\n' + '\n'.join(s.o) + '\n</page>\n</ipe>\n'
        p = os.path.join(D, nombre + '.ipe')
        open(p, 'w', encoding='utf-8', newline='\n').write(doc)
        r = subprocess.run([IPE, '-pdf', p, os.path.join(D, nombre + '.pdf')], capture_output=True, text=True)
        print(nombre, r.returncode, (r.stdout + r.stderr).strip()[-300:])

z = Dib(); Y = 180
# referencia y observador
z.caja(20, 110, Y + 55, ['Referencia (irx)', '$x_r,\\ v_r,\\ \\theta_r,\\ \\dot\\theta_r$'], h=34)
z.caja(20, 110, Y - 20, ['Observador'])
z.circ(140, Y); z.texto(150, Y + 16, '$-$')
z.linea([(110, Y - 20), (122, Y - 20), (122, Y), (132, Y)]); z.texto(116, Y - 30, '$\\hat{\\mathbf{x}}$')
z.linea([(110, Y + 50), (140, Y + 50), (140, Y + 8)]); z.texto(148, Y + 40, '$\\mathbf{x}_r$', ha='left')
z.caja(160, 215, Y, ['$-K_o$'])
z.flecha((148, Y), (160, Y)); z.texto(154, Y + 9, '$\\mathbf{e}$')
z.circ(240, Y)
z.flecha((215, Y), (232, Y))
z.linea([(110, Y + 62), (240, Y + 62), (240, Y + 8)]); z.texto(175, Y + 71, '$r_{ff}=v_r/r_w-\\dot\\theta_r$')
# reparto con el yaw
z.caja(262, 352, Y, ['Reparto', '$r_R=r+\\Delta\\omega/2$', '$r_L=r-\\Delta\\omega/2$'], h=70)
z.flecha((248, Y), (262, Y)); z.texto(255, Y + 9, '$r$')
for sg, lado in ((1, 'R'), (-1, 'L')):
    y = Y + 25*sg
    z.flecha((352, y), (372, y)); z.circ(380, y)
    z.caja(400, 450, y, ['PI', f'rueda {lado}'], h=26)
    z.flecha((388, y), (400, y))
    z.caja(470, 540, y, ['$255\\,v_' + lado + '/V_{bat}$'], h=20)
    z.flecha((450, y), (470, y))
    z.flecha((540, y), (565, y))
    z.texto(372, y + 14*sg, '$-$')
z.texto(553, Y + 33, 'PWM', size='tiny')
z.caja(565, 645, Y, ['Driver,', 'motores,', 'cuerpo', 'y ruedas'], h=90)
# velocidad de cada rueda (diferencia de cuentas) a su PI
z.linea([(605, Y + 45), (605, Y + 70), (380, Y + 70), (380, Y + 33)]); z.texto(492, Y + 78, '$\\hat\\omega_R$ (cuentas)')
z.linea([(605, Y - 45), (605, Y - 60), (380, Y - 60), (380, Y - 33)]); z.texto(492, Y - 52, '$\\hat\\omega_L$ (cuentas)')
# mediciones al observador
z.linea([(645, Y), (670, Y), (670, Y - 150), (65, Y - 150), (65, Y - 35)])
z.texto(675, Y - 40, '$n_L,\\ n_R,\\ \\omega_g$', ha='left')
# lazo de yaw
z.caja(540, 640, Y - 100, ['$\\psi=r_w(\\alpha_R-\\alpha_L)/d_w$'], h=20)
z.linea([(670, Y - 100), (640, Y - 100)])
z.circ(510, Y - 100); z.flecha((540, Y - 100), (518, Y - 100)); z.texto(528, Y - 89, '$-$')
z.caja(460, 560, Y - 130, ['girar: $\\psi_r$ cicloidal'], h=18)
z.flecha((510, Y - 121), (510, Y - 108))
z.caja(330, 470, Y - 100, ['PI de yaw $+\\,d_w\\dot\\psi_r/r_w$', 'saturado en $\\pm15$ rad/s'], h=30)
z.flecha((502, Y - 100), (470, Y - 100))
z.linea([(330, Y - 100), (307, Y - 100), (307, Y - 35)]); z.texto(300, Y - 70, '$\\Delta\\omega$', ha='right')
z.guardar('lazos_cascada', 745, 280)
