# MATLAB

Visión y planeación del pick & place. Requiere MATLAB R2026b con Image Processing Toolbox, MATLAB Coder y el Support Package for Raspberry Pi Hardware. Detalle y por qué hay funciones propias en [Toolboxes y funciones propias](#toolboxes-y-funciones-propias).

**Contraseña de la Pi:** ningún archivo la trae escrita. Antes de correr cualquier script, en la consola de MATLAB:
```matlab
setenv('PI_PASS', 'tu_contraseña');
```

## `laptop/` — Etapa 1: todo desde la laptop

La laptop pide la foto a la Pi con `raspi()` / `webcam()`, procesa en MATLAB y mueve el robot por Ethernet con el SDK de Python (`py.xarm.wrapper.XArmAPI`).

| Orden | Archivo | Qué hace | Guarda |
|---|---|---|---|
| 1 | `camera_calibration.m` | Detecta las 4 marcas y calcula la homografía píxel → mm | `calibracion.mat` |
| 2 | `robot_calibration.m` | Ajusta la transformación mesa → robot con puntos medidos | `calibracion_robot.mat`, `calib_robot.txt` |
| 3 | `camera_pieces.m` | Detecta las 7 piezas por color, su contorno y su centro en mm | `piezas_etapa1.mat` |
| 4 | `camera_targets.m` | Detecta piezas y huecos de la charola | `vision_completa.mat` |
| 5 | `pick_and_place.m` | Flujo completo: foto, charola, ángulos, paralaje, orden óptimo y ejecución | — |

`pick_and_place.m` es la v3.1: tiene las mismas optimizaciones y arreglos que la versión de la Pi (recorte al área, una pasada de color, etiquetado que separa piezas pegadas, charola por su forma conocida, cruz/círculo por forma, ramificación y poda).

## `pi/` — Etapa 2: todo en la Raspberry Pi

Funciones `%#codegen`. Al correrlas en la laptop **solo compilan** y mandan el `.elf` a la Pi; se ejecutan en la Pi por SSH.

| Archivo | Qué hace | Lee | Escribe (en `~/pickplace/`) |
|---|---|---|---|
| `rasp_camera_calibration.m` | Homografía y recorte; fija exposición y blanco | cámara | `calib_cam.txt`, `calib_cam.ppm` |
| `rasp_vision.m` | Detección, plan, ejecución (llama a `ejecutar.py`) y verificación final | cámara, `calib_cam.txt`, `calib_robot.txt`, `params.txt` | `movimientos.txt`, `deteccion.ppm`, `clases.ppm`, `objetos.ppm`, `verificacion.ppm` |

```bash
# En la Pi, sin sudo
DISPLAY=:0 $(find ~/MATLAB_ws -name rasp_camera_calibration.elf | head -1); echo "salida $?"
DISPLAY=:0 $(find ~/MATLAB_ws -name rasp_vision.elf | head -1); echo "salida $?"
```

Salida de `rasp_vision`: `0` OK · `1` falla · `4` quedaron huecos vacíos en la verificación.

## Toolboxes y funciones propias

Qué toolboxes usa el código, y por qué varias funciones de `rasp_vision.m` y `rasp_camera_calibration.m` están escritas a mano aunque exista una función de toolbox que hace algo parecido.

### Toolboxes usadas

| Toolbox / paquete | Funciones | Dónde |
|---|---|---|
| **Image Processing Toolbox** | `rgb2gray`, `imhist`, `bwlabel`, `regionprops` (Area, Centroid, BoundingBox), `imfill` | Pi (`rasp_vision`, `rasp_camera_calibration`) |
| | `rgb2hsv`, `strel`, `imopen`/`imclose`, `bwareaopen`, `bwboundaries`, `fitgeotform2d` | Solo laptop (etapa 1) |
| **MATLAB Coder** | `%#codegen`, `coder.target`, `coder.ceval` (`system`, `rename`, `exit`), `coder.cinclude` | Pi: todo se compila a C y se despliega como `.elf` |
| **MATLAB Support Package for Raspberry Pi Hardware** | `targetHardware`, `deploy`, `raspi`, `webcam`, `snapshot`, `displayImage` | Pi |
| MATLAB base (interfaz con Python) | `py.xarm.wrapper.XArmAPI` | Solo laptop (etapa 1) |

Computer Vision Toolbox, Signal Processing Toolbox y Statistics and Machine Learning Toolbox están instaladas, pero el código no las usa.

### Funciones propias vs. toolbox

| Función propia | Toolbox que podía hacerlo | Por qué se escribió a mano |
|---|---|---|
| `clasificar`: RGB→HSV + 7 umbrales en una pasada, con brillo normalizado | `rgb2hsv` + máscaras lógicas (IPT); se usa en la laptop | `rgb2hsv` crea una matriz `double` H×W×3 y después hacen falta 7 máscaras. En la Pi una sola pasada guarda un `uint8` por píxel: O(N) con poca memoria. |
| `etiquetarPorColor`: Union-Find que solo une píxeles del mismo color a ≤ 3 px y absorbe manchas chicas | `bwlabel` / `bwconncomp` + `imclose` + `bwareaopen` (IPT) | `bwlabel` sobre la máscara total une dos piezas de distinto color que se tocan. Hacerlo por color son 7 pasadas más morfología; el Union-Find es una sola pasada y trata rojo y naranja como un grupo. La búsqueda de raíz va en línea porque llamar a una función copiaba ~3 MB por llamada en el `.elf`. |
| `statsComp` + `areaEnvolvente`: solidez con la envolvente convexa (cadena monótona de Andrew) y proporción de ejes | `regionprops(...,'Solidity','MajorAxisLength','MinorAxisLength')` (IPT) | `Solidity` no es compatible con generación de código. |
| `orientacionBorde`: armónico *k* de la firma polar del borde | `regionprops(...,'Orientation')` (IPT) | `Orientation` usa la elipse de inercia; en cuadrado, pentágono, estrella y cruz esa elipse es casi un círculo y el ángulo no es confiable. Hace falta la simetría *k* de cada figura. |
| `anguloAgarre`, `energiaBordes`: Sobel en un círculo de ~7 mm | `imgradient` / `imgradientxy` / `edge` (IPT) | Solo se necesita el gradiente en 7 ventanas pequeñas; la toolbox lo calcula y lo guarda en todo el recorte. |
| `poseRectCharola`: centro y eje largo por momentos | `regionprops(...,'Centroid','Orientation')` (IPT) | Equivalente; se dejó con momentos para controlar la convención del eje (lado de 210 mm). |
| `homografia`: sistema lineal 8×8 con las 4 marcas | `fitgeotform2d(...,'projective')` (IPT); se usa en la laptop | Con 4 correspondencias exactas basta un sistema lineal directo, compatible con codegen. |
| `ajusteRigido`: Kabsch con SVD de 2×2 | `estgeotform2d(...,'rigid')` (Computer Vision Toolbox) | Son ≤ 7 puntos sin valores atípicos, así que no hace falta RANSAC ni otra toolbox; además se agrega el centro de la charola cuando solo se ve un hueco. |
| `ordenPoda`: ramificación y poda con bloqueos | `intlinprog` (Optimization Toolbox) con el problema como TSP entero | El reto evalúa el diseño y la complejidad del algoritmo propio; n ≤ 7 y hay restricciones de precedencia (no soltar encima de una pieza aún no recogida). |
| `dibujarLinea`, `dibujarCruz`, `pintarBorde` | `insertShape`, `insertMarker` (Computer Vision Toolbox); `bwperim` (IPT) | Unas líneas y cruces no justifican otra toolbox dentro del `.elf`. |
| `fijarCamara`: exposición y balance de blancos con `v4l2-ctl` | Objeto `webcam` del paquete de Raspberry Pi | El `webcam` se usa solo para la resolución; la exposición y el balance se fijan por `v4l2-ctl` para que los umbrales HSV no cambien con la luz. |
| Homografía + corrección por altura (`Hcam`, `hPieza`) | `estimateCameraParameters` + `undistortImage` (Computer Vision Toolbox) | La cámara está casi vertical y el recorte es central; la homografía con el factor de paralaje basta sin tablero de calibración. |
| `ejecutar.py` (SDK de xArm en Python) | Robotics System Toolbox (`inverseKinematics`, trayectorias) | El controlador del Lite 6 ya resuelve la cinemática inversa y el reto pide usar Python. |

### Criterio

Se usa la toolbox donde compila a C y resuelve el caso (`bwlabel`, `regionprops`, `imfill`, `imhist`, `rgb2gray`). El código propio queda para lo que **no es compatible con codegen**, lo que la toolbox **no resuelve** (piezas pegadas de distinto color, orientación de figuras simétricas) y lo que el reto pide **diseñar y analizar** (orden óptimo).
