#!/usr/bin/env python3
"""Monitor ROS 2 de SOLO LECTURA. No crea publicadores ni mueve el robot.

Ejecutar desde la raíz del repositorio con ROS 2 Jazzy activado:
python3 navegacion_autonoma/planificacion/monitor_ros_dfs.py
"""
import argparse
import json
import sys
from pathlib import Path
from time import monotonic

sys.path.insert(0, str(Path(__file__).resolve().parent))
from preflight_ros import diagnosticar, scan_valido, odom_valida


def main():
    p = argparse.ArgumentParser(description='Preflight pasivo DFS: /scan, /odom, /cmd_vel')
    p.add_argument('--intervalo', type=float, default=1.0)
    p.add_argument('--jsonl', type=Path, default=None, help='Registro opcional de cambios de estado')
    a = p.parse_args()
    if not 0.1 <= a.intervalo <= 60:
        p.error('intervalo debe estar entre 0.1 y 60 segundos')

    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        from nav_msgs.msg import Odometry
    except ImportError as exc:
        raise SystemExit('ROS 2 no está disponible en este intérprete. Activa /opt/ros/jazzy/setup.bash') from exc

    class MonitorDFS(Node):
        def __init__(self):
            super().__init__('monitor_pasivo_integracion_dfs')
            self.scan_t = None
            self.odom_t = None
            self.scan_ok = False
            self.odom_ok = False
            self.ultimo_estado = None
            self.fh = None
            if a.jsonl:
                a.jsonl.parent.mkdir(parents=True, exist_ok=True)
                self.fh = a.jsonl.open('a', encoding='utf-8')
            self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
            self.create_subscription(Odometry, '/odom', self.on_odom, 10)
            self.create_timer(a.intervalo, self.revisar)
            self.get_logger().info('MONITOR PASIVO: no publica /cmd_vel ni autoriza movimiento')

        def on_scan(self, msg):
            self.scan_t = monotonic()
            self.scan_ok = scan_valido(msg.ranges, msg.range_min, msg.range_max,
                                         msg.angle_increment)

        def on_odom(self, msg):
            self.odom_t = monotonic()
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            self.odom_ok = odom_valida(p.x, p.y, (q.x, q.y, q.z, q.w),
                                        msg.twist.twist.linear.x,
                                        msg.twist.twist.angular.z)

        def revisar(self):
            info = self.get_publishers_info_by_topic('/cmd_vel')
            tipos = [entry.topic_type for entry in info]
            estado = diagnosticar(tiempo_actual=monotonic(),
                ultimo_scan=self.scan_t, ultimo_odom=self.odom_t,
                scan_correcto=self.scan_ok, odom_correcta=self.odom_ok,
                tipos_publicadores_cmd=tipos)
            clave = (estado.apto_preflight, estado.publicadores_cmd_vel,
                     estado.observaciones)
            if clave == self.ultimo_estado:
                return
            self.ultimo_estado = clave
            texto = ('PRECHECK LECTURAS Y EXCLUSIVIDAD: '+
                     ('OK' if estado.apto_preflight else 'NO APTO')+
                     ' | publicadores /cmd_vel='+str(estado.publicadores_cmd_vel)+
                     ' | '+('; '.join(estado.observaciones) or 'sin incidencias observadas'))
            if estado.apto_preflight:
                self.get_logger().info(texto)
            else:
                self.get_logger().warning(texto)
            if self.fh:
                self.fh.write(json.dumps({'tiempo_monotonico':monotonic(),
                    'apto_preflight':estado.apto_preflight,
                    'publicadores_cmd_vel':estado.publicadores_cmd_vel,
                    'observaciones':list(estado.observaciones)},ensure_ascii=False)+'\n')
                self.fh.flush()

        def cerrar(self):
            if self.fh:
                self.fh.close()

    rclpy.init()
    node = MonitorDFS()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cerrar()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
