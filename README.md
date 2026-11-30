# TE2004B-Origin-PickPlace-Lite6

Celda pick & place guiada por visión: un **UFACTORY Lite 6** coloca 7 piezas impresas en 3D en su hueco de una charola, a partir de **una sola foto**. Team **Origin**, TE2004B Advanced Embedded Systems Design, Tec de Monterrey Campus Puebla.

![Celda pick & place](media/workcell_iso.jpg)

## Contenido actual

```
TE2004B-Origin-PickPlace-Lite6/
├── cad/
│   ├── README.md                 # medidas, colores, montaje e impresión
│   ├── workcell_lite6.FCMacro    # modelo paramétrico de la celda (FreeCAD 1.x)
│   ├── make_camera_extensor.py   # generador del extensor de cámara (CadQuery)
│   └── parts/                    # 7 piezas, charola de 8 huecos, extensor (STL/STEP)
└── media/                        # capturas de FreeCAD y renders
```

Próximamente: código de visión (MATLAB → Raspberry Pi), control del robot (Python) y la Wiki.

| Vista frontal (campo de visión y alcance) | Área de trabajo |
|---|---|
| ![](media/workcell_front.jpg) | ![](media/workspace_iso.jpg) |

| Vista superior del área | Montaje de la cámara | Pinza abierta |
|---|---|---|
| ![](media/workspace_top.jpg) | ![](media/camera_mount.png) | ![](media/gripper_open.png) |

Detalles de piezas, charola, extensor e impresión en [`cad/README.md`](cad/README.md).

## Autor

Luis Fernando Salazar Hernández — Ingeniería en Robótica y Sistemas Digitales, Tec de Monterrey Campus Puebla.
