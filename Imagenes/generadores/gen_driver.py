# -*- coding: utf-8 -*-
# Genera Imagenes/driver_dcl.ipe: puente H con 4 llaves (MOSFET) y sus diodos,
# en tres estados (encendido, apagado lento, apagado rapido), con el camino de
# la corriente resaltado. Reusa el estilo (ipestyle) del archivo existente.
import re
P = r'C:\Users\Francisco Miranda\Desktop\ProyectoCyS\Imagenes\driver_dcl.ipe'
src = open(P, encoding='utf-8').read()
head = src[:src.index('<page>')]

out = []
def path(pts, stroke='black', pen='heavier', closed=False, fill=None, arrow=None, dash=None):
    a = f'<path stroke="{stroke}" pen="{pen}"'
    if fill: a += f' fill="{fill}"'
    if arrow: a += f' arrow="{arrow}"'
    if dash: a += f' dash="{dash}"'
    a += '>\n'
    a += f'{pts[0][0]:.2f} {pts[0][1]:.2f} m\n'
    for x, y in pts[1:]:
        a += f'{x:.2f} {y:.2f} l\n'
    if closed: a += 'h\n'
    out.append(a + '</path>')

def circle(x, y, r, pen='fat', fill=None, stroke='black'):
    f = f' fill="{fill}"' if fill else ''
    out.append(f'<path stroke="{stroke}" pen="{pen}"{f}>\n{r} 0 0 {r} {x:.2f} {y:.2f} e\n</path>')

def text(x, y, s, ha='center', va='center', size='normal'):
    s = s.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
    out.append(f'<text transformations="translations" pos="{x:.2f} {y:.2f}" stroke="black" '
               f'type="label" halign="{ha}" valign="{va}" size="{size}">{s}</text>')

TOP, BOT, MID = 200, 20, 110
def panel(ox, cerrados, camino, titulo):
    L, R, B = ox + 60, ox + 240, ox + 14
    llaves = ((L, 175, 135, 'Q_1'), (L, 85, 45, 'Q_2'), (R, 175, 135, 'Q_3'), (R, 85, 45, 'Q_4'))
    # 1) cables
    path([(B, 124), (B, TOP), (R, TOP)])
    path([(B, 104), (B, BOT), (R, BOT)])
    path([(L, MID), (R, MID)])
    for x, ya, yb, nom in llaves:
        path([(x, TOP if ya == 175 else MID), (x, ya)])
        path([(x, yb), (x, MID if yb == 135 else BOT)])
        xd, y1, y2 = x + 20, yb + 5, ya - 5
        path([(x, y1), (xd, y1), (xd, y2), (x, y2)], pen='normal')
    # 2) llaves (MOSFET como interruptor)
    for x, ya, yb, nom in llaves:
        if nom in cerrados:
            path([(x, yb), (x, ya)], pen='fat')
        else:
            path([(x, yb), (x - 11, ya - 6)], pen='fat')
    # 3) camino de la corriente
    path(camino(L, R, B), stroke='red', pen='fat')
    # 4) componentes encima
    for x, ya, yb, nom in llaves:
        circle(x, ya, 1.8, pen='normal', fill='black')
        circle(x, yb, 1.8, pen='normal', fill='black')
        text(x - 16 if x == L else x + 30, (ya + yb) / 2, f'${nom}$', ha='right' if x == L else 'left')
        xd, yc = x + 20, (ya + yb) / 2
        path([(xd - 6, yc - 6), (xd + 6, yc - 6), (xd, yc + 5)], pen='normal', closed=True, fill='black')
        path([(xd - 6, yc + 6), (xd + 6, yc + 6)], pen='heavier')
    path([(B - 10, 124), (B + 10, 124)], pen='fat')      # placa larga (+)
    path([(B - 5, 104), (B + 5, 104)], pen='ultrafat')   # placa corta (-)
    text(B - 8, 132, '$+$', size='small')
    text(B - 12, 114, '$V_{bat}$', ha='right')
    path([(L + 22, MID - 6), (L + 52, MID - 6), (L + 52, MID + 6), (L + 22, MID + 6)], pen='fat', closed=True, fill='white')
    text(L + 37, MID + 15, '$R_m$')
    path([(L + 62, MID - 6), (L + 92, MID - 6), (L + 92, MID + 6), (L + 62, MID + 6)], pen='fat', closed=True, fill='black')
    text(L + 77, MID + 15, '$L_a$')
    circle(L + 126, MID, 13, fill='white')
    text(L + 126, MID, 'M')
    text(L + 126, MID + 21, '$e_b$')
    path([(R - 30, MID + 8), (R - 14, MID + 8)], pen='heavier', arrow='normal/normal')
    text(R - 22, MID + 16, '$i$')
    text(ox + 127, -2, titulo, size='small')

def c_on(L, R, B):     # Q1 y Q4: bateria -> Q1 -> carga -> Q4 -> bateria
    return [(B, 104), (B, BOT), (R, BOT), (R, MID), (L, MID), (L, TOP), (B, TOP), (B, 124)]
def c_lento(L, R, B):  # Q2 y Q4: la carga queda en corto por abajo
    return [(L, MID), (R, MID), (R, BOT), (L, BOT), (L, MID)]
def c_rapido(L, R, B): # todo abierto: diodos de Q3 y Q2, la corriente entra a la bateria
    xd3, xd2 = R + 20, L + 20
    return [(L, MID), (R, MID), (R, 140), (xd3, 140), (xd3, 170), (R, 170), (R, TOP), (B, TOP), (B, 124),
            (B, 104), (B, BOT), (L, BOT), (L, 50), (xd2, 50), (xd2, 80), (L, 80), (L, MID)]

# Pagina 1: (a) y (b). Pagina 2: (c), a la izquierda (el informe recorta la
# mitad derecha y pone al lado el circuito del motor).
def pagina(objs):
    return '<page>\n<layer name="alpha"/>\n<view layers="alpha" active="alpha"/>\n' + '\n'.join(objs) + '\n</page>\n'
panel(40,  {'Q_1', 'Q_4'}, c_on,     '(a) encendido: $Q_1$ y $Q_4$')
panel(360, {'Q_2', 'Q_4'}, c_lento,  '(b) apagado, decaimiento lento: $Q_2$ y $Q_4$')
p1 = out[:]; out.clear()
panel(40,  set(),          c_rapido, '(c) apagado, decaimiento rápido: todo abierto')
p2 = out[:]
head = head + '<ipestyle name="hoja">\n<layout paper="660 230" origin="0 16" frame="660 230"/>\n</ipestyle>\n'
doc = head + pagina(p1) + pagina(p2) + '</ipe>\n'
open(P, 'w', encoding='utf-8', newline='\n').write(doc)
print('ok', len(out))
