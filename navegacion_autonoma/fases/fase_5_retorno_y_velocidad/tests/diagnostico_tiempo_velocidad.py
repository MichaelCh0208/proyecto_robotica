#!/usr/bin/env python3
"""Diagnostico pasivo ROS2: compara segundos reales/simulados y velocidad.

No publica /cmd_vel. Usa el sello de tiempo del mensaje /odom, sin puente /clock.
"""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistStamped


def tiempo_stamp(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Medidor(Node):
    def __init__(self, ventana):
        super().__init__('diagnostico_tiempo_velocidad_pasivo')
        self.ventana = ventana
        self.odom_previa = None
        self.ultimo_comando = None
        self.t0 = time.monotonic()
        self.ultimo_reporte = self.t0
        self.reiniciar()
        self.create_subscription(Odometry, '/odom', self.odom_cb, 50)
        self.create_subscription(TwistStamped, '/cmd_vel', self.cmd_cb, 50)
        self.create_timer(.2, self.reporte_si_toca)
        self.get_logger().info('Diagnostico PASIVO; no publica /cmd_vel. '
                               'Comparacion /odom (tiempo de simulacion) y reloj real.')

    def reiniciar(self):
        self.dt_sim = 0.0
        self.dist = 0.0
        self.int_v_odom = 0.0
        self.int_v_cmd = 0.0
        self.n = 0
        self.n_cmd = 0
        self.n_invalidos = 0

    def cmd_cb(self, msg):
        self.ultimo_comando = msg.twist.linear.x
        self.n_cmd += 1

    def odom_cb(self, msg):
        ts = tiempo_stamp(msg.header.stamp)
        p = msg.pose.pose.position
        if self.odom_previa is not None:
            ant_ts, ax, ay = self.odom_previa
            dt = ts - ant_ts
            # Rechazar saltos de timestamp por reset o pausa prolongada.
            if 0 < dt <= .5:
                self.dt_sim += dt
                self.dist += math.hypot(p.x - ax, p.y - ay)
                self.int_v_odom += msg.twist.twist.linear.x * dt
                if self.ultimo_comando is not None:
                    self.int_v_cmd += self.ultimo_comando * dt
                self.n += 1
            elif dt != 0:
                self.n_invalidos += 1
        self.odom_previa = (ts, p.x, p.y)

    def reporte_si_toca(self):
        t = time.monotonic()
        dt_real = t - self.ultimo_reporte
        if dt_real < self.ventana:
            return
        if self.dt_sim > 0 and self.n >= 3:
            rtf = self.dt_sim / dt_real
            v_xy_sim = self.dist / self.dt_sim
            v_xy_real = self.dist / dt_real
            v_odom = self.int_v_odom / self.dt_sim
            v_cmd = self.int_v_cmd / self.dt_sim if self.n_cmd else float('nan')
            self.get_logger().info(
                f'ventana: real={dt_real:.2f}s sim={self.dt_sim:.2f}s '
                f'RTF={rtf:.3f}; recorrido={self.dist:.3f}m; '
                f'v_cmd_media={v_cmd:.3f}m/s; v_odom_media={v_odom:.3f}m/s; '
                f'v_xy_sim={v_xy_sim:.3f}m/s; v_xy_real={v_xy_real:.3f}m/s; '
                f'odom_muestras={self.n}; cmd_mensajes={self.n_cmd}; '
                f'saltos_stamp={self.n_invalidos}')
        else:
            self.get_logger().warning(
                'Sin muestras odometricas suficientes con stamps crecientes. '
                'Comprobar /odom y puente; si Gazebo esta pausado, reanudarlo.')
        self.ultimo_reporte = t
        self.reiniciar()


def main():
    p = argparse.ArgumentParser(description='Diagnostico pasivo tiempo/velocidad ROS2 Gazebo')
    p.add_argument('--ventana', type=float, default=5.0, help='Segundos REALES entre informes')
    args = p.parse_args()
    if args.ventana < 2:
        p.error('--ventana debe ser >= 2 segundos')
    rclpy.init()
    nodo = Medidor(args.ventana)
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
