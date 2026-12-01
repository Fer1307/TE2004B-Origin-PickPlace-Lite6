"""make_camera_extensor.py

Reto: Pick and place usando visión computacional, Raspberry Pi y MATLAB
TE2004B Diseño de sistemas embebidos avanzados - Grupo 501
Tecnológico de Monterrey, Campus Puebla - Noviembre 2026

Equipo Origin
  Luis Fernando Salazar Hernández   A01738527
  Magdaleno Pérez Olmos             A01739632
  Fatima Valeria Huerta Cabrera     A01739997

Profesores
  Dr. César Torres Huitzil    Módulo 1: Análisis y diseño de algoritmos
  Dr. David Antonio Torres    Módulo 2: Procesamiento digital de señales
  Dr. Emmanuel Torres Ríos    Módulo 3: Arquitecturas de memoria compartida

Extensor lateral para la cámara (CadQuery).

Barra que saca la cámara 165 mm hacia un lado del tripié, para que quede sobre el área
de trabajo mirando hacia abajo mientras el tripié se queda afuera del área blanca.

Se monta DE CANTO: la cabeza del tripié se inclina 90° para que su placa quede vertical y
la base de 40 x 40 mm se atornilla contra ella. Así los 30 mm de la barra quedan en vertical
y la barra es 8 veces más rígida a la flexión vertical que acostada (b·h³): la cámara vibra
mucho menos cuando se mueve la mesa o el tripié.

  - Extremo del tripié (x = 0): barreno de 1/4" + bolsa para tuerca hexagonal 1/4"-20
    (el tornillo de la placa del tripié rosca en la tuerca). La base cuadrada evita que la
    barra gire alrededor del tornillo.
  - Extremo de la cámara (x = LARGO): barreno de 1/4" con caja para la cabeza del
    tornillo. El tornillo (horizontal) va a la rosca del clip de la webcam; la bisagra del
    clip se gira para que la cámara mire hacia abajo.
  - Dos ranuras para cinchos que sujetan el cable USB a lo largo de la barra.

Imprimir con la cara de 30 x 165 mm sobre la cama (las capas quedan a lo largo de la barra), PETG, 4 paredes, 40 % de relleno.
Unidades: mm.  Uso:  python make_camera_extensor.py  -> parts/camera_extensor.step/.stl
"""
import math
import os

import cadquery as cq

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "parts")

LARGO = 165.0          # eje del tripié -> eje de la cámara
ANCHO, ALTO = 30.0, 15.0
PAD = 40.0             # base cuadrada sobre la placa del tripié
END_R = ANCHO / 2      # punta redonda del lado de la cámara
D_TORN = 6.6           # paso para tornillo 1/4"
TUERCA_AF, TUERCA_H = 11.5, 6.0     # tuerca 1/4"-20 (11.1 mm entre caras + holgura)
CAJA_D, CAJA_H = 12.5, 5.0          # caja para la cabeza del tornillo de la cámara
CINCHO_W, CINCHO_H = 4.0, 2.5       # ranura para cincho
CINCHO_X = (55.0, 115.0)


def extensor():
    barra = (cq.Workplane("XY").center(LARGO / 2, 0).rect(LARGO, ANCHO).extrude(ALTO))
    pad = cq.Workplane("XY").rect(PAD, PAD).extrude(ALTO).edges("|Z").fillet(4.0)
    punta = cq.Workplane("XY").center(LARGO, 0).circle(END_R).extrude(ALTO)
    cuerpo = barra.union(pad).union(punta)
    cuerpo = cuerpo.edges(">Z or <Z").fillet(1.5)

    # tripié: paso + tuerca cautiva desde arriba
    paso = cq.Workplane("XY").circle(D_TORN / 2).extrude(ALTO + 1)
    tuerca = (cq.Workplane("XY").workplane(offset=ALTO - TUERCA_H)
              .polygon(6, TUERCA_AF / math.cos(math.radians(30))).extrude(TUERCA_H + 1))
    # cámara: paso + caja para la cabeza
    paso_c = cq.Workplane("XY").center(LARGO, 0).circle(D_TORN / 2).extrude(ALTO + 1)
    caja = (cq.Workplane("XY").workplane(offset=ALTO - CAJA_H).center(LARGO, 0)
            .circle(CAJA_D / 2).extrude(CAJA_H + 1))
    cuerpo = cuerpo.cut(paso).cut(tuerca).cut(paso_c).cut(caja)

    # ranuras para cinchos (atraviesan la barra a lo ancho, cerca de la cara superior)
    for x in CINCHO_X:
        ranura = (cq.Workplane("XZ", origin=(0, ANCHO / 2 + 1, 0)).center(x, ALTO - 4.0)
                  .rect(CINCHO_W, CINCHO_H).extrude(ANCHO + 2))
        cuerpo = cuerpo.cut(ranura)
    return cuerpo


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    pieza = extensor()
    cq.exporters.export(pieza, os.path.join(OUT, "camera_extensor.step"))
    cq.exporters.export(pieza, os.path.join(OUT, "camera_extensor.stl"),
                        tolerance=0.05, angularTolerance=0.1)
    print("escrito en", OUT)
