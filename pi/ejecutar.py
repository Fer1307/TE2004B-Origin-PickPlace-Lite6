#!/usr/bin/env python3
"""ejecutar.py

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

Ejecuta en el UFACTORY Lite 6 el plan que deja rasp_vision.elf en movimientos.txt.
Es la parte en Python del sistema: MATLAB Coder no puede generar C para el SDK
del xArm, así que el .elf calcula todo y este script solo valida y mueve.

Uso:
  python ejecutar.py                     # usa /home/origin_labs/pickplace/movimientos.txt
  python ejecutar.py prueba.txt          # otro archivo
  python ejecutar.py prueba.txt --seco   # solo valida el archivo; no conecta ni mueve

Formato (una orden por línea, '#' = comentario):
  HOME
  MOV,x,y,z,roll,pitch,yaw,v,a      mm, grados, mm/s, mm/s^2
  PINZA,ABRIR|CERRAR,t              t = segundos de espera
  FIN                               obligatorio al final (confirma que el archivo está completo)

Antes de mover se valida todo el archivo contra los límites de seguridad.
Códigos de salida: 0 ok | 1 error de movimiento | 2 archivo inválido | 3 sin conexión
"""
import math
import sys
import time

# ---------- Límites de seguridad (cualquier orden fuera de ellos invalida el plan) ----------
IP_ROBOT   = "192.168.1.171"
ALCANCE    = 415.0           # mm, radio máximo en XY
Z_MIN      = 85.0            # mm, nunca bajar de aquí
Z_MAX      = 250.0
V_MAX      = 300.0           # mm/s
A_MAX      = 2000.0          # mm/s^2
Z_SEGURA   = 150.0           # a dónde sube si algo falla
V_HOME, A_HOME = 40, 300     # HOME: movimiento articular [°/s, °/s^2]

ARCHIVO = "/home/origin_labs/pickplace/movimientos.txt"


def leer_plan(ruta):
    """Lee y valida TODO el archivo antes de mover. Regresa lista de órdenes o lanza ValueError."""
    with open(ruta, encoding="utf-8") as f:
        lineas = [l.strip() for l in f]
    plan = []
    fin = False
    for n, l in enumerate(lineas, 1):
        if not l or l.startswith("#"):
            continue
        if fin:
            raise ValueError(f"línea {n}: hay órdenes después de FIN")
        c = [x.strip() for x in l.split(",")]
        cmd = c[0].upper()
        if cmd == "FIN":
            fin = True
        elif cmd == "HOME":
            plan.append(("HOME",))
        elif cmd == "MOV":
            if len(c) != 9:
                raise ValueError(f"línea {n}: MOV necesita 8 números")
            x, y, z, ro, pi, ya, v, a = map(float, c[1:])
            if math.hypot(x, y) > ALCANCE:
                raise ValueError(f"línea {n}: fuera de alcance ({math.hypot(x, y):.1f} > {ALCANCE} mm)")
            if not Z_MIN <= z <= Z_MAX:
                raise ValueError(f"línea {n}: z = {z} fuera de [{Z_MIN}, {Z_MAX}]")
            if not (0 < v <= V_MAX and 0 < a <= A_MAX):
                raise ValueError(f"línea {n}: velocidad/aceleración fuera de límite")
            plan.append(("MOV", x, y, z, ro, pi, ya, v, a))
        elif cmd == "PINZA":
            if len(c) != 3 or c[1].upper() not in ("ABRIR", "CERRAR"):
                raise ValueError(f"línea {n}: usa PINZA,ABRIR|CERRAR,t")
            plan.append(("PINZA", c[1].upper() == "ABRIR", float(c[2])))
        else:
            raise ValueError(f"línea {n}: orden desconocida '{c[0]}'")
    if not fin:
        raise ValueError("falta FIN: el archivo está incompleto")
    if not plan:
        raise ValueError("el archivo no tiene órdenes")
    return plan


CICLOS_PINZA = 2             # ciclos cerrar/abrir al arrancar (la primera orden de la pinza a veces no actúa)
T_CICLO      = 1.0           # s por movimiento de la rutina


def preparar_pinza(arm):
    """Rutina de arranque: cierra y abre la pinza varias veces y la deja ABIERTA.
    En el firmware v1.12.7 la primera orden de la pinza a veces no se ejecuta (se perdió
    el pentágono por eso); con esta rutina la pinza ya respondió antes de la primera pieza."""
    if arm.state not in (1, 2):              # 1 = moviéndose, 2 = listo/en reposo
        raise RuntimeError(f"robot no está listo para la pinza (estado {arm.state})")
    for _ in range(CICLOS_PINZA):
        revisar(arm.close_lite6_gripper(), "pinza cerrar (arranque)", arm)
        time.sleep(T_CICLO)
        revisar(arm.open_lite6_gripper(), "pinza abrir (arranque)", arm)
        time.sleep(T_CICLO)
    arm.stop_lite6_gripper()
    print(f"Pinza lista: {CICLOS_PINZA} ciclos cerrar/abrir, queda abierta.")


def revisar(codigo, que, arm):
    if codigo != 0:
        err = arm.get_err_warn_code()
        raise RuntimeError(f"{que}: código {codigo}, controlador {err}")


def ejecutar(plan):
    from xarm.wrapper import XArmAPI

    arm = XArmAPI(IP_ROBOT)
    if not arm.connected:
        print("ERROR: no hay conexión con el robot")
        return 3
    try:
        arm.clean_error(); arm.clean_warn(); time.sleep(0.5)
        revisar(arm.motion_enable(enable=True), "motion_enable", arm)
        revisar(arm.set_mode(0), "set_mode", arm)
        revisar(arm.set_state(0), "set_state", arm)
        time.sleep(0.5)
        preparar_pinza(arm)

        t0 = time.time()
        for k, o in enumerate(plan, 1):
            if o[0] == "HOME":
                revisar(arm.move_gohome(speed=V_HOME, mvacc=A_HOME, wait=True), "HOME", arm)
            elif o[0] == "MOV":
                _, x, y, z, ro, pi, ya, v, a = o
                revisar(arm.set_position(x=x, y=y, z=z, roll=ro, pitch=pi, yaw=ya,
                                         speed=v, mvacc=a, wait=True), f"MOV paso {k}", arm)
            else:  # PINZA
                _, abrir, t = o
                c = arm.open_lite6_gripper() if abrir else arm.close_lite6_gripper()
                revisar(c, f"PINZA paso {k}", arm)
                time.sleep(t)
                arm.stop_lite6_gripper()
        print(f"OK: {len(plan)} órdenes en {time.time() - t0:.1f} s")
        return 0

    except Exception as e:
        print(f"ERROR: {e}")
        try:  # intenta dejarlo arriba y quieto
            arm.clean_error(); arm.clean_warn()
            arm.motion_enable(enable=True); arm.set_mode(0); arm.set_state(0)
            _, p = arm.get_position()
            if p and p[2] < Z_SEGURA:
                arm.set_position(x=p[0], y=p[1], z=Z_SEGURA, roll=p[3], pitch=p[4], yaw=p[5],
                                 speed=30, mvacc=200, wait=True)
        except Exception:
            pass
        return 1
    finally:
        time.sleep(0.2)
        arm.disconnect()


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    seco = "--seco" in sys.argv
    ruta = args[0] if args else ARCHIVO
    try:
        plan = leer_plan(ruta)
    except (OSError, ValueError) as e:
        print(f"ARCHIVO INVÁLIDO ({ruta}): {e}")
        return 2
    print(f"Plan válido: {len(plan)} órdenes ({sum(o[0] == 'MOV' for o in plan)} MOV)")
    if seco:
        return 0
    return ejecutar(plan)


if __name__ == "__main__":
    sys.exit(main())
