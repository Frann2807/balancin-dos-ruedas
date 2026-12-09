# -*- coding: utf-8 -*-
"""Recorta los PDF que exporta exportar_bloques_simulink.m al contenido
del diagrama (sin el candado de la biblioteca, abajo a la izquierda).
Uso, desde la raiz del repo:  python simulacion/scripts/recortar_pdf_simulink.py
Requiere PyMuPDF (import fitz)."""
import glob
import os
import fitz

RAIZ = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
MARGEN = 6

for f in sorted(glob.glob(os.path.join(RAIZ, 'Imagenes', 'simulink', '*.pdf'))):
    d = fitz.open(f)
    p = d[0]
    p.set_cropbox(p.mediabox)
    alto = p.rect.height
    cajas = [dr['rect'] for dr in p.get_drawings()]
    cajas += [fitz.Rect(b[:4]) for b in p.get_text('blocks')]
    cajas += [fitz.Rect(i['bbox']) for i in p.get_image_info()]
    # fuera: el candado de la biblioteca (esquina inferior izquierda) y
    # rectangulos del tamano de la hoja (fondo)
    cajas = [c for c in cajas if not (c.x1 < 60 and c.y0 > alto - 80)
             and c.width < p.rect.width * 0.9 and not c.is_empty]
    if not cajas:
        print('vacio:', f)
        continue
    r = cajas[0]
    for c in cajas[1:]:
        r |= c
    r = (r + (-MARGEN, -MARGEN, MARGEN, MARGEN)) & p.mediabox
    p.set_cropbox(r)
    tmp = f + '.tmp'
    d.save(tmp, garbage=3, deflate=True)
    d.close()
    os.replace(tmp, f)
    print('%-28s %5.0f x %4.0f pt' % (os.path.basename(f), r.width, r.height))
