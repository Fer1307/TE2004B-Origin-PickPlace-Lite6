# TE2004B-Origin-PickPlace-Lite6

Celda pick & place guiada por visión: un **UFACTORY Lite 6** coloca 7 piezas impresas en 3D en su hueco de una charola, a partir de **una sola foto**. Team **Origin**, TE2004B Advanced Embedded Systems Design, Tec de Monterrey Campus Puebla.

![Celda pick & place](media/workcell_iso.jpg)

## Cómo funciona

```mermaid
flowchart LR
    CAM[Cámara 630 mm] --> V[rasp_vision.elf<br/>color, charola, ángulos, orden]
    V --> TXT[(movimientos.txt)]
    TXT --> PY[ejecutar.py<br/>xarm-python-sdk]
    PY --> R[Lite 6]
    R --> VER[2.ª foto: verificación]
```

## Diagrama de flujo

Cada decisión que falla termina en "Reportar error" con su código de salida: 2 archivos incompletos, 1 detección o secuencia inválida, 3 falla del robot y 4 huecos vacíos.

<p align="center"><img src="media/process_flowchart.png" alt="Diagrama de flujo del proceso" width="420"></p>

## Algoritmos

| Etapa | Algoritmo | Complejidad (tiempo) |
|---|---|---|
| [Calibración de la cámara](https://github.com/Fer1307/TE2004B-Origin-PickPlace-Lite6/wiki/Algoritmos#algoritmo-2-calibración-de-la-cámara) | Marcas por umbral relativo + homografía de 4 puntos | $`O(N+m^4)`$ |
| [Calibración del robot](https://github.com/Fer1307/TE2004B-Origin-PickPlace-Lite6/wiki/Algoritmos#algoritmo-3-calibración-del-robot) | Ajuste afín por mínimos cuadrados | $`O(p+q)`$ |
| [Detección](https://github.com/Fer1307/TE2004B-Origin-PickPlace-Lite6/wiki/Algoritmos#algoritmo-4-detección-y-clasificación-de-piezas-y-huecos) | HSV en una pasada + etiquetado [Union-Find](https://github.com/Fer1307/TE2004B-Origin-PickPlace-Lite6/wiki/Algoritmos#algoritmo-5-etiquetado-por-color-mediante-union-find) por color | $`O(N+U+c\log c)`$ |
| [Pose de la charola](https://github.com/Fer1307/TE2004B-Origin-PickPlace-Lite6/wiki/Algoritmos#algoritmo-6-estimación-de-la-pose-de-la-charola-mediante-kabsch) | Kabsch (SVD de 2×2) | $`O(h+n)`$ |
| [Orientación](https://github.com/Fer1307/TE2004B-Origin-PickPlace-Lite6/wiki/Algoritmos#algoritmo-7-orientación-de-las-piezas-y-del-poste-de-agarre) | Armónico de simetría $`k`$ + armónico 4 del gradiente | $`O(\sum_i(B_i+b_i+g_i))`$ |
| [Paralaje y coordenadas](https://github.com/Fer1307/TE2004B-Origin-PickPlace-Lite6/wiki/Algoritmos#algoritmo-8-corrección-por-paralaje-y-transformación-al-robot) | $`X_c=N+(X-N)(1-h/H_{cam})`$ + transformación afín | $`O(n+h)`$ |
| [Orden de recogida](https://github.com/Fer1307/TE2004B-Origin-PickPlace-Lite6/wiki/Algoritmos#algoritmo-9-optimización-del-orden-mediante-ramificación-y-poda) | Ramificación y poda (DFS iterativo) | peor caso $`O(n^2\,n!)`$, ~250 nodos en la práctica |
| [Plan y ejecución](https://github.com/Fer1307/TE2004B-Origin-PickPlace-Lite6/wiki/Algoritmos#algoritmo-10-generación-y-ejecución-del-plan-pick-and-place) | $`7n+3`$ órdenes validadas en [Python](https://github.com/Fer1307/TE2004B-Origin-PickPlace-Lite6/wiki/Algoritmos#algoritmo-11-validación-y-ejecución-de-órdenes-en-python) | $`O(n)`$ |
| [Verificación](https://github.com/Fer1307/TE2004B-Origin-PickPlace-Lite6/wiki/Algoritmos#algoritmo-12-verificación-visual-de-la-colocación) | Bordes Sobel del poste en cada hueco | $`O(N)`$ |

$`N`$: píxeles del recorte · $`n`$: piezas (≤ 7) · $`h`$: huecos · $`m`$: marcas candidatas · $`c`$: componentes · $`U`$: costo de Union-Find. Pseudocódigo completo y diagramas de flujo de las calibraciones en [Algoritmos](https://github.com/Fer1307/TE2004B-Origin-PickPlace-Lite6/wiki/Algoritmos).

## Contenido

```
TE2004B-Origin-PickPlace-Lite6/
├── cad/                  # piezas, charola, extensor de cámara y modelo de la celda (FreeCAD)
├── matlab/
│   ├── laptop/           # Etapa 1: calibración y pick & place desde la laptop
│   └── pi/               # Etapa 2: visión compilada a .elf para la Raspberry Pi
├── pi/                   # ejecutar.py, params.txt, calibración del robot e instalación en la Pi
├── docs/                 # algoritmos en LaTeX (.tex) para el reporte
└── media/                # capturas de FreeCAD y renders
```

Cada carpeta tiene su README con el orden de ejecución. La documentación completa (hardware, etapas, errores, parámetros y algoritmos) está en la [Wiki](https://github.com/Fer1307/TE2004B-Origin-PickPlace-Lite6/wiki).

## Inicio rápido (Raspberry Pi)

```bash
# 1. Solo si se movió la cámara
DISPLAY=:0 $(find ~/MATLAB_ws -name rasp_camera_calibration.elf | head -1)
# 2. Ciclo completo (foto, plan, robot, verificación)
DISPLAY=:0 $(find ~/MATLAB_ws -name rasp_vision.elf | head -1); echo "salida $?"
```

| Vista frontal (campo de visión y alcance) | Área de trabajo |
|---|---|
| ![](media/workcell_front.jpg) | ![](media/workspace_iso.jpg) |

| Vista superior del área | Montaje de la cámara | Pinza abierta |
|---|---|---|
| ![](media/workspace_top.jpg) | ![](media/camera_mount.png) | ![](media/gripper_open.png) |

Detalles de piezas, charola, extensor e impresión en [`cad/README.md`](cad/README.md).

## Autor

Team **Origin**. Luis Fernando Salazar Hernández — Ingeniería en Robótica y Sistemas Digitales, Tec de Monterrey Campus Puebla.
