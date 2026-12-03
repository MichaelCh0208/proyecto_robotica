#!/usr/bin/env python3
"""Lanzador supervisado de la primera conexión DFS S -> N0.

Reutiliza los scripts de los pasos 8, 9, 11, 12 y 12.1, sin cambiar
los controladores geométricos. Requiere --mover para autorizar desplazamiento.
Se aborta cerrado: un error NUNCA crea una arista DFS.
"""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
from datetime import datetime

HERE = Path(__file__).resolve().parent
SCRIPTS = {
    'reserva': 'vincular_s_n0_dfs.py',
    'geometria': 'monitor_geometria_raiz_dfs.py',
    'reposo': 'monitor_llegada_ros_dfs.py',
    'controlador': 'controlador_aproximacion_ros_dfs.py',
}


class LanzamientoRechazado(RuntimeError):
    pass


def leer_json(ruta: Path) -> dict:
    x = json.loads(Path(ruta).read_text(encoding='utf-8'))
    if not isinstance(x, dict):
        raise LanzamientoRechazado(f'JSON no es un objeto: {ruta}')
    return x


def validar_inicio(inicio: dict):
    if inicio.get('estado') != 'inicio_validado' or any(
        inicio.get(k) is not True for k in
        ('odometria_reciente', 'scan_reciente', 'robot_detenido', 'entrada_habilitada')
    ):
        raise LanzamientoRechazado('Inicio S no validado: registrar S nuevamente')
    if not isinstance(inicio.get('sesion_odom'), str) or not inicio['sesion_odom']:
        raise LanzamientoRechazado('Falta sesión odométrica válida')


def verificar_reserva(reserva: dict, inicio: dict, max_control: float, espera: float):
    if reserva.get('estado') != 'pendiente' or reserva.get('sesion_odom') != inicio['sesion_odom']:
        raise LanzamientoRechazado('Reserva distinta del inicio o no pendiente')
    identificador = reserva.get('id_maniobra')
    if not isinstance(identificador, str) or not identificador or identificador == 'ID_RESERVADO':
        raise LanzamientoRechazado('Identificador de maniobra inválido')
    t0, plazo = reserva.get('instante_reserva_monotonico'), reserva.get('plazo_maniobra_s')
    if any(not isinstance(v, (int, float)) or isinstance(v, bool) or not math.isfinite(v) for v in (t0, plazo)):
        raise LanzamientoRechazado('Reloj o plazo inválido')
    restante = t0 + plazo - time.monotonic()
    if restante < max_control + espera + 3.0:
        raise LanzamientoRechazado(f'Reserva insuficiente: quedan {restante:.1f}s')
    return identificador


def validar_evidencias(geometria: dict, reposo: dict, ident: str):
    if geometria.get('id_maniobra') != ident or reposo.get('id_maniobra') != ident:
        raise LanzamientoRechazado('Las evidencias tienen identificadores distintos')
    if geometria.get('estado_captura') != 'geometria_fase4_confirmada':
        raise LanzamientoRechazado('Geometría no confirmada: ' + str(geometria.get('motivo')))
    if reposo.get('estado') != 'reposo_validado' or reposo.get('evento_controlador_completado') is not True:
        raise LanzamientoRechazado('Reposo no confirmado: ' + str(reposo.get('motivo')))
    if not isinstance(geometria.get('eventos'), list) or not geometria['eventos']:
        raise LanzamientoRechazado('No hay secuencia geométrica verificable')


def contar_cmd_vel(s: str):
    def extraer(etiqueta):
        m = re.search(r'^\s*' + re.escape(etiqueta) + r'\s*:\s*(\d+)\s*$', s, re.M)
        if not m:
            raise LanzamientoRechazado('No se pudo leer ' + etiqueta + ' de /cmd_vel')
        return int(m.group(1))
    return extraer('Publisher count'), extraer('Subscription count')


def verificar_ros():
    try:
        r = subprocess.run(['ros2', 'topic', 'info', '/cmd_vel', '-v'],
                           text=True, capture_output=True, timeout=12, check=True)
        pubs, subs = contar_cmd_vel(r.stdout)
        if pubs != 0 or subs != 1 or 'Node name: ros_gz_bridge' not in r.stdout:
            raise LanzamientoRechazado(
                f'/cmd_vel no exclusivo: publicadores={pubs}, suscriptores={subs}; se requiere 0/1 y ros_gz_bridge')
        topics = subprocess.run(['ros2', 'topic', 'list'], text=True, capture_output=True,
                                timeout=12, check=True)
        names = set(topics.stdout.splitlines())
        if not {'/scan', '/odom'}.issubset(names):
            raise LanzamientoRechazado('Faltan /scan o /odom en ROS 2')
        # Los monitores antiguos con nombre idéntico podrían producir una sincronización falsa.
        nodes = subprocess.run(['ros2', 'node', 'list'], text=True, capture_output=True,
                               timeout=12, check=True)
        if any(s in nodes.stdout.splitlines() for s in
               ('/monitor_geometria_raiz_dfs', '/monitor_llegada_ros_dfs')):
            raise LanzamientoRechazado('Existen monitores de una prueba anterior; detenerlos antes de comenzar')
    except (OSError, subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
        raise LanzamientoRechazado(f'Prechequeo ROS falló: {exc}') from exc


def iniciar(cmd, archivo: Path):
    fh = archivo.open('w', encoding='utf-8', buffering=1)
    try:
        proc = subprocess.Popen(cmd, cwd=HERE.parents[1], stdout=fh,
                                stderr=subprocess.STDOUT, start_new_session=True)
        return proc, fh
    except Exception:
        fh.close()
        raise


def detener(proc, grace=7.0):
    if proc is None or proc.poll() is not None:
        return
    # Controlador y monitores reciben SIGINT para ejecutar cierre y parada.
    try:
        os.killpg(proc.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=grace)
        return
    except subprocess.TimeoutExpired:
        pass
    try:
        os.killpg(proc.pid, signal.SIGTERM)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=3)
    except subprocess.TimeoutExpired:
        # No declarar parada segura si el controlador no salió.
        raise LanzamientoRechazado('Un proceso no respondió a SIGINT/SIGTERM: verificar paro del robot manualmente')


def esperar_procesos(control, geom, reposo, deadline):
    # El control termina primero y da oportunidad a los monitores de confirmar reposo.
    while control.poll() is None:
        for monitor in (geom, reposo):
            if monitor.poll() is not None and monitor.returncode != 0:
                raise LanzamientoRechazado('Un monitor terminó con error antes del controlador')
        if time.monotonic() > deadline:
            raise LanzamientoRechazado('Tiempo máximo global excedido')
        time.sleep(.15)
    # El adaptador actual puede retornar 0 aun si emitió fallida: la evidencia manda.
    while geom.poll() is None or reposo.poll() is None:
        if time.monotonic() > deadline:
            raise LanzamientoRechazado('Monitores excedieron el tiempo máximo')
        time.sleep(.15)


def crear_carpeta(base: Path):
    base.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    for n in range(100):
        ruta = base / f's_n0_{stamp}_{os.getpid()}_{n:02d}'
        try:
            ruta.mkdir()
            return ruta
        except FileExistsError:
            pass
    raise LanzamientoRechazado('No se pudo crear carpeta única')


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--inicio', required=True, type=Path, help='Evidencia inicio_validado del MISMO Gazebo activo')
    p.add_argument('--salidas', type=Path, default=Path('resultados_dfs_ejemplo/lanzamientos'))
    p.add_argument('--mover', action='store_true', help='Autoriza movimiento real SIMULADO en Gazebo')
    p.add_argument('--plazo', type=float, default=300.)
    p.add_argument('--max-segundos', type=float, default=150.)
    p.add_argument('--espera-monitores', type=float, default=8.)
    a = p.parse_args(argv)
    if not a.mover:
        p.error('El lanzador es conservador: para realizar el ensayo supervisado use --mover')
    if any(not math.isfinite(v) or v <= 0 for v in (a.plazo, a.max_segundos, a.espera_monitores)):
        p.error('Plazos deben ser finitos y positivos')
    if a.plazo <= a.max_segundos + a.espera_monitores + 15:
        p.error('--plazo debe exceder tiempo de control + sincronización + 15s')
    a.inicio = a.inicio.resolve()
    a.salidas = a.salidas.resolve()
    procesos = []
    control = None
    fh = []
    ruta = None
    error = None
    try:
        inicio = leer_json(a.inicio)
        validar_inicio(inicio)
        for nombre in SCRIPTS.values():
            if not (HERE / nombre).is_file():
                raise LanzamientoRechazado(f'Falta archivo: {HERE / nombre}')
        verificar_ros()
        ruta = crear_carpeta(a.salidas)
        # Reservar JUSTO antes de iniciar monitores; reutilizar CLI existente.
        reserva = ruta / 'reserva.json'
        inicio_copia = ruta / 'inicio_copia.json'
        inicio_copia.write_bytes(a.inicio.read_bytes())
        preparar = subprocess.run([sys.executable, str(HERE / SCRIPTS['reserva']), 'preparar',
                                  '--inicio', str(inicio_copia), '--reserva', str(reserva),
                                  '--plazo', str(a.plazo)], cwd=HERE.parents[1],
                                  text=True, capture_output=True, timeout=12)
        (ruta / 'preparacion.log').write_text(preparar.stdout + preparar.stderr, encoding='utf-8')
        if preparar.returncode != 0:
            raise LanzamientoRechazado('La reserva fue rechazada: revisar preparacion.log')
        ident = verificar_reserva(leer_json(reserva), inicio, a.max_segundos, a.espera_monitores)
        print(f'RESERVA: {ident} | sesión={inicio["sesion_odom"]} | evidencia={ruta}', flush=True)
        timeout_monitor = a.max_segundos + 35
        geometria = ruta / 'geometria.json'
        llegada = ruta / 'reposo.json'
        for clave, dest in (('geometria', geometria), ('reposo', llegada)):
            cmd = [sys.executable, '-u', str(HERE / SCRIPTS[clave]),
                   '--id-maniobra', ident, '--salida', str(dest),
                   '--max-segundos', str(timeout_monitor)]
            proc, stream = iniciar(cmd, ruta / f'{clave}.log')
            procesos.append(proc); fh.append(stream)
        # Breve chequeo de vida; el controlador verifica los receptores DDS.
        time.sleep(.6)
        if any(x.poll() is not None for x in procesos):
            raise LanzamientoRechazado('Monitor no pudo iniciar: revisar logs')
        ident = verificar_reserva(leer_json(reserva), inicio, a.max_segundos, a.espera_monitores)
        cmd = [sys.executable, '-u', str(HERE / SCRIPTS['controlador']), '--mover',
               '--id-maniobra', ident, '--reserva', str(reserva),
               '--max-segundos', str(a.max_segundos), '--espera-monitores', str(a.espera_monitores)]
        control, stream = iniciar(cmd, ruta / 'controlador.log')
        fh.append(stream)
        print('CONTROLADOR INICIADO. Supervisar Gazebo. Ctrl+C cancela; no confirma arista.', flush=True)
        esperar_procesos(control, procesos[0], procesos[1], time.monotonic()+a.max_segundos+40)
        if control.returncode != 0:
            raise LanzamientoRechazado(f'El controlador terminó con código {control.returncode}')
        if not geometria.is_file() or not llegada.is_file():
            raise LanzamientoRechazado('No se generaron ambas evidencias')
        validar_evidencias(leer_json(geometria), leer_json(llegada), ident)
        # Confirmación offline del módulo EXISTENTE: revalida identidad, tiempos y geometría.
        enlace = ruta / 'conexion_confirmada'
        confirmar = subprocess.run([sys.executable, str(HERE / SCRIPTS['reserva']), 'confirmar',
                                   '--inicio', str(inicio_copia), '--reserva', str(reserva),
                                   '--geometria', str(geometria), '--reposo', str(llegada),
                                   '--salida', str(enlace)], cwd=HERE.parents[1],
                                   capture_output=True, text=True, timeout=15)
        (ruta / 'confirmacion.log').write_text(confirmar.stdout+confirmar.stderr,encoding='utf-8')
        if confirmar.returncode != 0:
            raise LanzamientoRechazado('Confirmación rechazada: ver confirmacion.log')
        print(f'CONEXIÓN CONFIRMADA S -> N0: {enlace / "grafo.svg"}', flush=True)
        return 0
    except KeyboardInterrupt:
        error = 'Interrumpido por usuario'
    except (LanzamientoRechazado, OSError, ValueError, subprocess.SubprocessError, json.JSONDecodeError) as exc:
        error = str(exc)
    finally:
        # Importantísimo: detener primero controlador (publica cero), luego monitores.
        try:
            detener(control)
        except LanzamientoRechazado as exc:
            error = f'{error or ""}; {exc}'
        for proc in procesos:
            try:
                detener(proc)
            except LanzamientoRechazado as exc:
                error = f'{error or ""}; {exc}'
        for stream in fh:
            stream.close()
        if error and ruta:
            (ruta / 'ERROR.txt').write_text(error + '\nNO se confirmó ninguna nueva conexión DFS.\n', encoding='utf-8')
    if error:
        print('ENSAYO NO CONFIRMADO:', error, file=sys.stderr)
        print('Si hay dudas sobre la parada, verificar el robot antes de repetir.', file=sys.stderr)
        if ruta:
            print('Logs y evidencias:', ruta, file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
