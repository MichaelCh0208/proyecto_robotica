#!/usr/bin/env python3
"""Monitor de evidencia ROS: eventos + reposo. PASIVO; nunca mueve ni registra DFS."""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry

from validacion_llegada_ros import ValidadorLlegada, extraer_pose_odom


class MonitorLlegada(Node):
    def __init__(self, id_maniobra: str):
        super().__init__('monitor_llegada_ros_dfs')
        self.validador = ValidadorLlegada(id_maniobra)
        self.error = None
        self.create_subscription(String, '/dfs/maniobra_estado', self.recibir_evento, 10)
        self.create_subscription(Odometry, '/odom', self.recibir_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.recibir_scan, 10)

    def recibir_evento(self, msg):
        try:
            if self.validador.registrar_evento(msg.data, time.monotonic()):
                self.get_logger().info('Evento recibido para la maniobra objetivo')
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self.error = str(exc)
            self.get_logger().error('Evento inválido: ' + str(exc))

    def recibir_odom(self, msg):
        try:
            self.validador.registrar_odom(extraer_pose_odom(msg, time.monotonic()))
        except (ValueError, TypeError) as exc:
            self.error = 'Odometría inválida: ' + str(exc)

    def recibir_scan(self, msg):
        # El contenido del barrido no se usa aquí para identificar el cruce.
        # Se valida que sea un barrido estructuralmente utilizable.
        if len(msg.ranges) >= 30 and msg.range_max > msg.range_min >= 0:
            self.validador.registrar_scan(time.monotonic())


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--id-maniobra', required=True)
    ap.add_argument('--salida', default='resultados_dfs_ejemplo/evidencia_llegada.json')
    ap.add_argument('--max-segundos', type=float, default=180.)
    args = ap.parse_args()
    if not math.isfinite(args.max_segundos) or args.max_segundos <= 0:
        ap.error('--max-segundos debe ser positivo')
    rclpy.init()
    nodo = MonitorLlegada(args.id_maniobra)
    inicio = time.monotonic()
    resultado = None
    try:
        nodo.get_logger().info('PASIVO: iniciar este monitor ANTES del controlador; no publica /cmd_vel')
        while rclpy.ok():
            rclpy.spin_once(nodo, timeout_sec=0.1)
            if nodo.error:
                break
            resultado = nodo.validador.resultado(time.monotonic())
            if resultado['estado'] in ('reposo_validado', 'fallida'):
                break
            if time.monotonic()-inicio >= args.max_segundos:
                break
    except KeyboardInterrupt:
        pass
    finally:
        if resultado is None or (resultado['estado'] not in ('reposo_validado','fallida')):
            resultado = nodo.validador.resultado(time.monotonic())
        if nodo.error:
            resultado['estado'] = 'error_validacion'
            resultado['motivo'] = nodo.error
        elif resultado['estado'] not in ('reposo_validado', 'fallida'):
            resultado['estado'] = 'incompleto'
            resultado['motivo'] = 'Interrumpido o excedió el tiempo antes de validar reposo'
        ruta = Path(args.salida)
        ruta.parent.mkdir(parents=True, exist_ok=True)
        ruta.write_text(json.dumps(resultado, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
        print('EVIDENCIA PASIVA:', ruta, '\n'+json.dumps(resultado,ensure_ascii=False,indent=2))
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
