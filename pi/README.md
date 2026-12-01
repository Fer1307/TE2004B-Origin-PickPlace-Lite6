# Raspberry Pi: ejecución del robot

Estos archivos van en `~/pickplace/` de la Pi. Los `.elf` los genera MATLAB en `~/MATLAB_ws/R2026b/` (no guardar nada ahí: se sobrescribe en cada deploy).

| Archivo | Qué es |
|---|---|
| `ejecutar.py` | Lee `movimientos.txt`, valida todo y mueve el Lite 6 (SDK de Python) |
| `params.txt` | Alturas, velocidades, trims, exposición, `moverRobot`. Se cambia sin recompilar |
| `calib_robot.txt` | Matriz afín mesa → robot (la escribe `robot_calibration.m`) |
| `movimientos_prueba.txt` | Plan seguro: va al centro de la mesa a z = 150, baja a 120, cierra y abre la pinza, gira 45° y regresa. Nunca baja a agarrar |
| `requirements.txt` | Versión del SDK probada |

No se suben (se generan en cada corrida): `movimientos.txt`, `calib_cam.txt`, `home.txt`, `*.ppm`.

## `ejecutar.py`

```bash
cd ~/pickplace
.venv/bin/python ejecutar.py movimientos_prueba.txt --seco   # solo valida, no mueve
.venv/bin/python ejecutar.py movimientos_prueba.txt          # mueve el robot
```

| Orden | Formato |
|---|---|
| Movimiento | `MOV,x,y,z,roll,pitch,yaw,v,a` (mm, °, mm/s, mm/s²) |
| Pinza | `PINZA,ABRIR\|CERRAR,t` (t = s de espera) |
| HOME / fin | `HOME` y `FIN` (obligatorio al final) |

- Valida **todo** antes de mover: alcance ≤ 415 mm, 85 ≤ z ≤ 250 mm, v ≤ 300 mm/s, a ≤ 2000 mm/s², órdenes conocidas y `FIN`.
- Al arrancar cierra y abre la pinza 2 veces (`CICLOS_PINZA`): con el firmware v1.12.7 la primera orden a veces no actúa.
- Si un movimiento falla, limpia el error, sube a z = 150 y sale.
- Salida: `0` OK · `1` falla de movimiento · `2` archivo inválido · `3` sin conexión.

## Instalación en la Pi

**Red del robot por cable** (Wi-Fi queda para SSH e internet):
```bash
sudo nmcli con add type ethernet ifname eth0 con-name robot \
  ipv4.method manual ipv4.addresses 192.168.1.50/24 \
  ipv4.never-default yes ipv6.method disabled connection.autoconnect-priority 10
sudo nmcli con up robot
ping -c 3 192.168.1.171
```

**Python 3.10 en paralelo** (sin tocar el Python del sistema):
```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
source ~/.local/bin/env
uv python install 3.10
mkdir -p ~/pickplace && cd ~/pickplace
uv venv --python 3.10 .venv
.venv/bin/python -m pip install -r requirements.txt   # o: uv pip install -r requirements.txt
```

**Cámara sin `sudo`:** el usuario debe estar en el grupo `video` (`groups`). Si alguna vez corriste un `.elf` con `sudo`:
```bash
sudo chown origin_labs:origin_labs ~/pickplace/*
```

**Compilación con MATLAB R2026b:** la Pi (Raspberry Pi OS Trixie) trae libcamera 0.8. Para que `raspi()` compile su servidor se usa un envoltorio de `g++` (`/usr/local/bin/g++`) y un encabezado `lc_compat.h` (`/usr/local/include/`), y se congela libcamera con `apt-mark hold`.

> Pendiente: copiar aquí el texto real de esos dos archivos (`cat /usr/local/bin/g++ /usr/local/include/lc_compat.h` en la Pi).
