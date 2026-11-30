# CAD: piezas, charola, extensor de cámara y modelo de la celda

![Celda completa](../media/workcell_iso.jpg)

## Contenido

| Ruta | Qué es |
|---|---|
| `parts/piece_*.stl` | Las 7 piezas que se usan (rectángulo, cruz, pentágono, cuadrado, triángulo, estrella, círculo) |
| `parts/tray_target.stl` | Charola de 110 × 210 × 12 mm con **8 huecos** (el del hexágono se pinta de negro y no se usa) |
| `parts/camera_extensor.stl/.step` | Extensor lateral de 165 mm entre el tripié y la cámara |
| `make_camera_extensor.py` | Generador del extensor (CadQuery) |
| `workcell_lite6.FCMacro` | Layout paramétrico de la celda en FreeCAD 1.x |

Los STL de las piezas y la charola son la fuente de verdad: son los que se imprimieron. No hay un script que los genere en su versión final.

## Área de trabajo

![Área de trabajo](../media/workspace_top.jpg)

- Papel blanco sobre un marco de cinta gris, con 4 marcas negras de 18 mm a **232 × 282 mm entre centros**.
- La charola va dentro del área; las piezas se dejan en cualquier lugar alrededor de ella.
- Cada hueco está pintado del color de su pieza. El hueco del hexágono queda negro.

## Piezas

Base de 0–10 mm (chaflán inferior de 1 mm, superior de 0.6 mm) y **poste cuadrado de 10 × 10 mm** de 10 a 20 mm. Altura total 20 mm.

| Pieza | Color | Medidas (mm) | Simetría |
|---|---|---|---|
| Rectángulo | Verde | 36 × 20 | 180° |
| Cruz | Rojo | 36 × 36 | 90° |
| Pentágono | Morado | 36.1 × 34.4 | 72° |
| Cuadrado | Rosa | 28 × 28 | 90° |
| Triángulo | Amarillo | 34.0 × 29.4 | 120° |
| Estrella | Azul | 37.1 × 35.3 | 72° |
| Círculo | Naranja | Ø36 | ∞ |

## Charola

- 110 × 210 × 12 mm, negra. Huecos de 8 mm de profundidad (piso a z = 4 mm), holgura de 1.0 mm por lado, embudo de 3 × 3 mm a 45°.
- Rejilla de 2 × 4, centros a x = ±27 mm, y = ±25 y ±75 mm del centro de la charola.

| Fila de atrás | Hexágono (negro) | Rectángulo | Cruz | Pentágono |
|---|---|---|---|---|
| **Fila de adelante** | **Cuadrado** | **Triángulo** | **Estrella** | **Círculo** |

## Extensor de cámara

![Vista frontal: tripié, extensor y campo de visión](../media/workcell_front.jpg)

![Montaje de la cámara](../media/camera_mount.png)

- Barra de 30 × 15 mm con **165 mm entre ejes**. Del lado del tripié lleva una base de 40 × 40 mm con tuerca cautiva de 1/4"-20; del lado de la cámara, paso de 1/4" con caja para la cabeza del tornillo.
- **Se monta de canto:** la cabeza del tripié se inclina 90° para que su placa quede vertical, y la base del extensor se atornilla contra ella. Así los 30 mm quedan en vertical y la barra es **8 veces más rígida** a la flexión vertical que acostada (la rigidez crece con el cubo del alto). Montada plana encima de la cabeza, la cámara vibraba al mover ligeramente la mesa o el tripié.
- El tripié queda **afuera del área blanca, a la derecha** viendo al robot de frente, con dos patas alineadas al borde del área y abiertas un poco más que ella; la tercera apunta hacia afuera. La cámara cuelga en la punta, con su ancho perpendicular a la barra, mirando hacia abajo con la lente a **630 mm** sobre la mesa.
- Dos ranuras para cinchos sujetan el cable USB.
- Para regenerarlo: `pip install cadquery` y luego `python make_camera_extensor.py`.

## Impresión (Bambu Lab H2S, PETG)

| Pieza | Paredes | Relleno | Notas |
|---|---|---|---|
| Piezas y charola | 3 | 15–20 % | Sin soportes, poste hacia arriba |
| Extensor | 4 | 40 % | Cara de 30 × 165 mm en la cama (capas a lo largo de la barra), sin soportes |

Probar **una** pieza en su hueco antes de imprimir el set completo.

## Macro de FreeCAD

Macro > Macros… > `workcell_lite6.FCMacro` > Ejecutar. Todos los valores están en los diccionarios del inicio (`WORKZONE`, `TRAY`, `PIECES`, `CAMERA`, `EXTENSOR`, `TRIPOD`, …). En el Report view imprime:

- el radio de cada pieza y cada hueco al eje del robot contra el límite de 415 mm;
- el tamaño de la vista de la cámara y si las 4 marcas quedan dentro;
- la posición de las patas del tripié y si chocan con la placa del robot o caen dentro del área.

**Archivos opcionales** (no se suben al repo; van junto a la macro):
- `3d_robot/Lite 6(LI10XX).STEP` de UFACTORY. Sin él se dibuja un robot simplificado.
- `3d_robot/Gripper Lite.STEP` de UFACTORY. Se coloca en la brida. En ese STEP los dedos vienen por fuera (instalación invertida, 38 mm); en la celda la pinza va en instalación normal (abre 0–16 mm). En `media/gripper_open.png` los dedos se movieron a la posición normal abierta, 16 mm.
- `UGREEN_CM831.step`. Sin él la cámara es una caja.

Las capturas `*.jpg` de `media/` son de esta macro en FreeCAD; `camera_mount.png` y `gripper_open.png` se generaron fuera de FreeCAD con la misma geometría.
