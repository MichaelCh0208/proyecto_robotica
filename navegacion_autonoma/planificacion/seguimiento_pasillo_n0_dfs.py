#!/usr/bin/env python3
"""Paso 14.3B: prueba supervisada de pasillo tras recuperar paredes de N0.

Usa ecuaciones de Fase 1 y el estimador segmentado experimental, NO instancia ControlPasillo
(ese nodo publica Twist, mientras el puente de este proyecto espera TwistStamped).
No clasifica la geometría final ni registra nodos/aristas DFS.
Por defecto SOLO diagnostico pasivo; --mover permite desplazamiento acotado.
"""
from __future__ import annotations
import argparse
import json
import sys
import time
from pathlib import Path
if __package__:
    from .seguimiento_pasillo_core import (
        MAX_AVANCE, MAX_TIEMPO, MAX_DESVIACION_RUMBO, MAX_DERIVA_LATERAL,
        MAX_EDAD, MUESTRAS, TIEMPO_RECUPERACION, UMBRAL_LATERAL,
        UMBRAL_PARADA, UMBRAL_PERMANENCIA, UMBRAL_PRECAUCION,
        UMBRAL_REPOSO_V, UMBRAL_REPOSO_W, V_AVANCE, V_PRECAUCION, W_MAX,
        SeguimientoPasilloCore, actualizar_racha_recuperacion,
        cargar_estimador, comando_control, desplazamiento_local, evaluar_medicion,
        limitar, normalizar,
    )
else:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from seguimiento_pasillo_core import (
        MAX_AVANCE, MAX_TIEMPO, MAX_DESVIACION_RUMBO, MAX_DERIVA_LATERAL,
        MAX_EDAD, MUESTRAS, TIEMPO_RECUPERACION, UMBRAL_LATERAL,
        UMBRAL_PARADA, UMBRAL_PERMANENCIA, UMBRAL_PRECAUCION,
        UMBRAL_REPOSO_V, UMBRAL_REPOSO_W, V_AVANCE, V_PRECAUCION, W_MAX,
        SeguimientoPasilloCore, actualizar_racha_recuperacion,
        cargar_estimador, comando_control, desplazamiento_local, evaluar_medicion,
        limitar, normalizar,
    )


def ejecutar(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import TwistStamped

    estimar_errores = cargar_estimador()

    class Seguimiento(Node):
        def __init__(self):
            super().__init__('seguimiento_pasillo_n0_dfs')
            self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10) if args.mover else None
            self.core = SeguimientoPasilloCore(
                mover=args.mover,
                validar_cierre_reposo=args.validar_cierre_reposo,
                max_segundos=args.max_segundos,
                max_avance=args.max_avance,
                estimador=estimar_errores,
                publicador_externo=self.publicador_externo,
                log=self.registrar_log,
            )
            self.command_sequence = 0
            self.finalizado = False
            self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
            self.create_subscription(Odometry, '/odom', self.odom_cb, qos_profile_sensor_data)
            self.create_timer(.05, self.paso)

        def scan_cb(self, msg):
            self.core.recibir_scan(msg, time.monotonic())

        def odom_cb(self, msg):
            self.core.recibir_odom(msg, time.monotonic())

        def publicador_externo(self):
            registrados = self.get_publishers_info_by_topic('/cmd_vel')
            esperado = 1 if self.pub else 0
            return (len(registrados) != esperado
                    or any(x.node_name != self.get_name() for x in registrados))

        def registrar_log(self, nivel, mensaje):
            logger = self.get_logger()
            if nivel == 'info':
                logger.info(mensaje)
            elif nivel == 'warning':
                logger.warning(mensaje)
            elif nivel == 'error':
                logger.error(mensaje)
            elif nivel == 'debug':
                logger.debug(mensaje)
            else:
                raise ValueError(f'Nivel de registro no admitido: {nivel}')

        def comando(self, v=0., w=0.):
            if self.pub is None:
                return
            m = TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'base_footprint'
            m.twist.linear.x = float(v)
            m.twist.angular.z = float(w)
            self.pub.publish(m)

        def paso(self):
            self.core.paso(time.monotonic())
            if self.pub is not None and self.command_sequence != self.core.command_sequence:
                self.command_sequence = self.core.command_sequence
                self.comando(*self.core.last_cmd)
            self.finalizado = self.core.finalizado

    rclpy.init()
    node = Seguimiento()
    try:
        while rclpy.ok() and not node.finalizado:
            rclpy.spin_once(node, timeout_sec=.05)
    except KeyboardInterrupt:
        if rclpy.ok():
            node.core.detener('interrumpido', 'Ctrl+C')
            node.comando()
    finally:
        if rclpy.ok():
            for _ in range(12):
                node.comando()
                rclpy.spin_once(node, timeout_sec=.05)
        c = node.core
        datos = {'tipo': 'seguimiento_pasillo_desde_n0', 'sesion_referencial': args.sesion,
                 'estado': c.estado, 'motivo': c.motivo, 'movimiento_real': args.mover,
                 'modo_validacion_cierre_reposo': args.validar_cierre_reposo,
                 'publica_cmd_vel': node.pub is not None,
                 'odometria_inicio': c.p0,
                 'odometria_final': c.pose() if c.odom else None,
                 'ultima_evaluacion': c.info,
                 'ultimo_rechazo_geometrico': c.ultimo_rechazo,
                 'conteo_rechazos_geometricos': c.rechazos,
                 'recuperaciones': c.recuperaciones,
                 'eventos_recuperacion': c.eventos_recuperacion,
                 'racha_cierre': c.racha_cierre,
                 'muestras_reposo': c.reposo,
                 'registra_nodo_dfs': False, 'registra_arista_dfs': False,
                 'advertencia': 'Cierre frontal candidato NO equivale a callejon sin salida validado.'}
        dest = Path(args.salida)
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_text(json.dumps(datos, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
        print(json.dumps(datos, indent=2, ensure_ascii=False))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    p = argparse.ArgumentParser(description='Seguimiento acotado de pasillo, con formulas de Fase 1 y TwistStamped')
    g = p.add_mutually_exclusive_group()
    g.add_argument('--mover', action='store_true')
    g.add_argument('--diagnostico', action='store_true')
    g.add_argument('--validar-cierre-reposo', action='store_true',
                   help='Ejecuta PARADA_CIERRE sin crear publicador ni mover el robot')
    p.add_argument('--sesion', default='laberinto-005')
    p.add_argument('--salida', required=True)
    p.add_argument('--max-segundos', type=float, default=MAX_TIEMPO)
    p.add_argument('--max-avance', type=float, default=MAX_AVANCE)
    a = p.parse_args()
    if not 0 < a.max_segundos <= MAX_TIEMPO or not 0 < a.max_avance <= MAX_AVANCE:
        p.error('Limites de tiempo o avance invalidos')
    ejecutar(a)


if __name__ == '__main__':
    main()
