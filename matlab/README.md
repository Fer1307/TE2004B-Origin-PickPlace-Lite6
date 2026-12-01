# MATLAB

Visión y planeación del pick & place. Requiere MATLAB R2026b con Image Processing Toolbox, MATLAB Coder y el Support Package for Raspberry Pi Hardware.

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
