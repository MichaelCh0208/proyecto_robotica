#!/usr/bin/env python3
"""Monitor pasivo para aproximacion a cierre frontal, sin clasificar nodo DFS.

ROS 2 Jazzy: /scan y /odom. No publica cmd_vel. Detecta persistencia de
un obstaculo frontal y guarda evidencia; no confirma fin de pasillo por si solo.
"""
import argparse
import json
import math
import time
from pathlib import Path


def minimo_sector_frontal(ranges, angle_min, angle_increment, maximo, semiancho_rad):
    """Distancia minima valida en el sector +/-semiancho alrededor del eje 0.

    Devuelve None si no hay medidas validas; +inf para medidas sin retorno
    es desconocido, no se interpreta como pared.
    """
    if not ranges or not math.isfinite(angle_min) or not math.isfinite(angle_increment) or angle_increment == 0:
        return None
    if not (math.isfinite(maximo) and maximo > 0):
        return None
    valores = []
    for i, r in enumerate(ranges):
        angulo = (angle_min + i * angle_increment + math.pi) % (2 * math.pi) - math.pi
        if abs(angulo) > semiancho_rad:
            continue
        if isinstance(r, (int, float)) and math.isfinite(r) and 0 < r <= maximo:
            valores.append(float(r))
    return min(valores) if valores else None


class EvidenciaFrontal:
    def __init__(self, umbral_m=0.50, consecutivos=5):
        if not (math.isfinite(umbral_m) and umbral_m > 0 and isinstance(consecutivos, int) and consecutivos > 0):
            raise ValueError('Parametros de deteccion invalidos')
        self.umbral_m = umbral_m
        self.consecutivos = consecutivos
        self.racha = 0
        self.total = 0
        self.ultimo_min = None
        self.confirmado = False

    def actualizar(self, minimo_m):
        self.total += 1
        self.ultimo_min = minimo_m
        if minimo_m is not None and math.isfinite(minimo_m) and 0 < minimo_m <= self.umbral_m:
            self.racha += 1
        else:
            self.racha = 0
        self.confirmado = self.racha >= self.consecutivos
        return self.confirmado


def main():
    p = argparse.ArgumentParser(description='Monitor pasivo del sector frontal; no registra nodos DFS')
    p.add_argument('--salida', required=True)
    p.add_argument('--umbral-m', type=float, default=0.50)
    p.add_argument('--consecutivos', type=int, default=5)
    p.add_argument('--semiancho-grados', type=float, default=12.0)
    p.add_argument('--max-segundos', type=float, default=120.0)
    args = p.parse_args()
    if not (0 < args.semiancho_grados <= 45 and 0 < args.max_segundos <= 3600):
        p.error('Semiancho o duracion no validos')
    estado = EvidenciaFrontal(args.umbral_m, args.consecutivos)
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry

    class Monitor(Node):
        def __init__(self):
            super().__init__('monitor_evento_frontal_dfs')
            self.pose = None
            self.primer_scan = None
            self.ultimo_scan = None
            self.espera_confirmacion = False
            self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
            self.create_subscription(Odometry, '/odom', self.odom_cb, 10)

        def odom_cb(self, msg):
            q = msg.pose.pose.orientation
            yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
            self.pose = {'x': float(msg.pose.pose.position.x), 'y': float(msg.pose.pose.position.y), 'yaw': yaw,
                         'velocidad_lineal': float(msg.twist.twist.linear.x), 'velocidad_angular': float(msg.twist.twist.angular.z)}

        def scan_cb(self, msg):
            sello = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            if self.ultimo_scan == sello:
                return
            self.ultimo_scan = sello
            if self.primer_scan is None:
                self.primer_scan = sello
            minimo = minimo_sector_frontal(msg.ranges, msg.angle_min, msg.angle_increment,
                                           msg.range_max, math.radians(args.semiancho_grados))
            confirmado = estado.actualizar(minimo)
            if estado.total % 10 == 0:
                self.get_logger().info(f'frente={minimo} m; racha={estado.racha}/{estado.consecutivos}; observaciones={estado.total}')
            if confirmado:
                self.espera_confirmacion = True

    rclpy.init()
    nodo = Monitor()
    t0 = time.monotonic()
    try:
        while rclpy.ok() and time.monotonic() - t0 < args.max_segundos:
            rclpy.spin_once(nodo, timeout_sec=0.15)
            if nodo.espera_confirmacion:
                break
    except KeyboardInterrupt:
        pass
    finally:
        resultado = {'tipo': 'observacion_frontal_pasiva',
                     'estado': 'obstaculo_frontal_persistente' if estado.confirmado else 'observacion_incompleta',
                     'umbral_m': args.umbral_m, 'semiancho_grados': args.semiancho_grados,
                     'barridos': estado.total, 'racha': estado.racha, 'minimo_frontal_m': estado.ultimo_min,
                     'pose_odom': nodo.pose, 'autoriza_movimiento': False, 'nodo_dfs_registrado': False,
                     'advertencia': 'Una pared frontal no demuestra por si sola un callejon sin salida ni una llegada DFS.'}
        ruta = Path(args.salida)
        ruta.parent.mkdir(parents=True, exist_ok=True)
        ruta.write_text(json.dumps(resultado, indent=2, ensure_ascii=False)+'\n', encoding='utf-8')
        print(json.dumps(resultado, indent=2, ensure_ascii=False))
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
