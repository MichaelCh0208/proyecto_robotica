#!/usr/bin/env python3
"""Paso 14.6: verificación pasiva conjunta de cierre y reposo desde N0.

NO crea publicadores, NO ejecuta el estado PARADA_CIERRE del controlador,
NO autoriza movimiento y NO crea nodos/aristas DFS.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

BASE = Path(__file__).resolve().parent
sys.path.insert(0, str(BASE))
from estimador_paredes_n0_dfs import estimar_errores_paredes_detalle, _rayo
from seguimiento_pasillo_n0_dfs import (
    evaluar_medicion, UMBRAL_PARADA, UMBRAL_LATERAL,
    MAX_EDAD, MUESTRAS, UMBRAL_REPOSO_V, UMBRAL_REPOSO_W,
)
try:
    from seguimiento_pasillo_n0_dfs import UMBRAL_PERMANENCIA
except ImportError as exc:
    raise SystemExit('Falta instalar la corrección H9: UMBRAL_PERMANENCIA') from exc


class VerificadorPasivo:
    """Dos contadores independientes de mensajes NUEVOS, con verificaciones conservadoras."""
    def __init__(self, *, permanencia=UMBRAL_PERMANENCIA, muestras=MUESTRAS):
        if permanencia <= 0 or muestras < 1:
            raise ValueError('Configuración inválida')
        self.permanencia = permanencia
        self.muestras = muestras
        self.racha_frontal = 0
        self.racha_reposo = 0
        self.barridos = 0
        self.odometrias = 0
        self.rechazos = {}
        self.ultima_lectura = None
        self.ultima_pose = None
        self.pose_inicial = None
        self.ultimo_frente = None
        self.min_frente = None
        self.ultima_razon = None
        self.ultimo_t_scan = None
        self.ultimo_t_odom = None
        self.confirmado = False
        self.evidencias = []

    def _rechazar(self, motivo):
        self.ultima_razon = motivo
        self.rechazos[motivo] = self.rechazos.get(motivo, 0) + 1

    @staticmethod
    def proximidad_bruta(scan):
        """Mismo criterio de rayos semicirculares del seguimiento 14.3E."""
        grados = list(range(0, 91, 5)) + list(range(270, 360, 5))
        validos = [p[0] for a in grados if (p := _rayo(scan, a)) is not None]
        if len(validos) < 8:
            return False, 'barrido_frontal_insuficiente'
        if min(validos) <= UMBRAL_LATERAL:
            return False, 'obstaculo_proximo'
        return True, None

    def registrar_odom(self, pose, v, w, instante):
        """Una llamada por mensaje Odometry nuevo. No cuenta de nuevo una muestra."""
        self.odometrias += 1
        self.ultimo_t_odom = instante
        if any(not math.isfinite(float(z)) for z in (*pose, v, w)):
            self.racha_reposo = 0
            self.racha_frontal = 0
            self._rechazar('odometria_no_finita')
            return
        self.ultima_pose = tuple(float(z) for z in pose)
        if self.pose_inicial is None:
            self.pose_inicial = self.ultima_pose
        if abs(v) <= UMBRAL_REPOSO_V and abs(w) <= UMBRAL_REPOSO_W:
            self.racha_reposo += 1
        else:
            self.racha_reposo = 0
            self.racha_frontal = 0
            self._rechazar('robot_en_movimiento')

    def registrar_scan(self, scan, instante):
        """Una llamada por LaserScan nuevo; no se basa en iteraciones de un temporizador."""
        self.barridos += 1
        self.ultimo_t_scan = instante
        if self.ultima_pose is None or self.ultimo_t_odom is None or instante - self.ultimo_t_odom > MAX_EDAD:
            self.racha_frontal = 0
            self._rechazar('odometria_ausente_u_obsoleta')
            return
        if self.racha_reposo == 0:
            self.racha_frontal = 0
            self._rechazar('reposo_no_verificado')
            return
        seguro, razon = self.proximidad_bruta(scan)
        if not seguro:
            self.racha_frontal = 0
            self._rechazar(razon)
            return
        lectura, razon = estimar_errores_paredes_detalle(scan)
        if lectura is None:
            self.racha_frontal = 0
            self._rechazar('geometria_' + str(razon))
            return
        try:
            evaluar_medicion(lectura, self.ultima_pose, self.pose_inicial)
        except (ValueError, TypeError, OverflowError) as exc:
            self.racha_frontal = 0
            self._rechazar('evaluacion_' + str(exc))
            return
        frente = float(lectura[2])
        self.ultima_lectura = lectura
        self.ultimo_frente = frente
        self.min_frente = frente if self.min_frente is None else min(self.min_frente, frente)
        if frente > self.permanencia:
            self.racha_frontal = 0
            self._rechazar('frente_supera_permanencia')
            return
        self.racha_frontal += 1
        self.ultima_razon = None
        self.evidencias.append({'frente_m': round(frente, 6), 'racha': self.racha_frontal})
        if len(self.evidencias) > self.muestras:
            self.evidencias.pop(0)

    def veredicto(self, ahora):
        frescos = (self.ultimo_t_odom is not None and self.ultimo_t_scan is not None
                   and 0 <= ahora - self.ultimo_t_odom <= MAX_EDAD
                   and 0 <= ahora - self.ultimo_t_scan <= MAX_EDAD)
        self.confirmado = (frescos and self.racha_frontal >= self.muestras
                           and self.racha_reposo >= self.muestras)
        return self.confirmado

    def resultado(self, ahora):
        confirmado = self.veredicto(ahora)
        return {
            'tipo': 'verificacion_pasiva_cierre_n0',
            'estado': 'condiciones_pasivas_compatibles' if confirmado else 'observacion_incompleta',
            'barridos': self.barridos,
            'odometrias': self.odometrias,
            'racha_frontal': self.racha_frontal,
            'racha_reposo': self.racha_reposo,
            'muestras_requeridas': self.muestras,
            'umbral_entrada_controlador_m': UMBRAL_PARADA,
            'umbral_permanencia_m': self.permanencia,
            'ultima_distancia_frontal_m': self.ultimo_frente,
            'minimo_frontal_valido_m': self.min_frente,
            'pose_odom': self.ultima_pose,
            'ultima_razon': self.ultima_razon,
            'conteo_rechazos': self.rechazos,
            'evidencias_frontales_recientes': self.evidencias,
            'publica_cmd_vel': False,
            'autoriza_movimiento': False,
            'ejecuto_estado_PARADA_CIERRE': False,
            'cierre_frontal_candidato_del_controlador': False,
            'registra_nodo_dfs': False,
            'registra_arista_dfs': False,
            'advertencia': ('Confirma condiciones pasivas, no la transición ROS PARADA_CIERRE, '
                            'ni un callejón sin salida, ni llegada DFS.'),
        }


def ejecutar_ros(argumentos):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry

    monitor = VerificadorPasivo()

    class NodoPasivo(Node):
        def __init__(self):
            super().__init__('monitor_cierre_pasivo_n0_dfs')
            self.create_subscription(LaserScan, '/scan', self.en_scan, qos_profile_sensor_data)
            self.create_subscription(Odometry, '/odom', self.en_odom, qos_profile_sensor_data)

        def en_scan(self, msg):
            monitor.registrar_scan(msg, time.monotonic())

        def en_odom(self, msg):
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            tw = msg.twist.twist
            monitor.registrar_odom((p.x, p.y, yaw), tw.linear.x, tw.angular.z, time.monotonic())

    rclpy.init()
    nodo = NodoPasivo()
    nodo.get_logger().info('MONITOR SOLO PASIVO: suscribe /scan y /odom; NO publica /cmd_vel')
    inicio = time.monotonic()
    try:
        while rclpy.ok() and time.monotonic()-inicio < argumentos.max_segundos:
            rclpy.spin_once(nodo, timeout_sec=0.1)
            if monitor.veredicto(time.monotonic()):
                break
    except KeyboardInterrupt:
        nodo.get_logger().info('Monitor interrumpido; generando evidencia parcial')
    finally:
        resultado = monitor.resultado(time.monotonic())
        destino = Path(argumentos.salida)
        destino.parent.mkdir(parents=True, exist_ok=True)
        destino.write_text(json.dumps(resultado, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
        print(json.dumps(resultado, ensure_ascii=False, indent=2))
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description='Paso 14.6: monitor pasivo conjunto N0, sin movimiento ni registro DFS')
    parser.add_argument('--salida', required=True)
    parser.add_argument('--max-segundos', type=float, default=20.0)
    args = parser.parse_args()
    if not math.isfinite(args.max_segundos) or not 0 < args.max_segundos <= 120:
        parser.error('--max-segundos debe estar entre 0 y 120')
    ejecutar_ros(args)


if __name__ == '__main__':
    main()
