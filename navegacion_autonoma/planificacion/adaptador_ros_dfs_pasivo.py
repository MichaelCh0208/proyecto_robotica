#!/usr/bin/env python3
"""Diagnóstico ROS 2 para el coordinador DFS: estrictamente pasivo.

No publica /cmd_vel, no reserva maniobras y no registra llegadas DFS.
Uso: python3 adaptador_ros_dfs_pasivo.py --segundos 5
"""
from __future__ import annotations

import argparse
import json
import math
import time


def estado_sensores(*, ahora, t_scan, t_odom, velocidad_lineal,
                    velocidad_angular, publicadores_cmd_vel, edad_maxima=0.75,
                    umbral_lineal=0.015, umbral_angular=0.05):
    """Dictamen conservador: datos ausentes/no finitos nunca validan reposo."""
    def reciente(t):
        return t is not None and math.isfinite(t) and 0 <= ahora-t <= edad_maxima
    scan_ok = reciente(t_scan)
    odom_ok = reciente(t_odom)
    velocidades_ok = (velocidad_lineal is not None and velocidad_angular is not None
                      and math.isfinite(velocidad_lineal) and math.isfinite(velocidad_angular))
    reposo = bool(odom_ok and velocidades_ok and
                  velocidad_lineal <= umbral_lineal and
                  velocidad_angular <= umbral_angular)
    libre = publicadores_cmd_vel == 0
    return {
        'scan_reciente': scan_ok,
        'odom_reciente': odom_ok,
        'reposo_odom': reposo,
        'publicadores_cmd_vel': publicadores_cmd_vel,
        'sin_publicadores_cmd_vel': libre,
        'prechecks_pasivos_validos': scan_ok and odom_ok and reposo and libre,
        'advertencia': 'El diagnóstico NO autentica una reserva DFS ni una llegada; tampoco autoriza movimiento.'
    }


def ejecutar(segundos: float, edad_maxima: float):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry

    class Observador(Node):
        def __init__(self):
            super().__init__('adaptador_dfs_pasivo')
            self.t_scan = None
            self.t_odom = None
            self.v = None
            self.w = None
            self.n_scan = 0
            self.n_odom = 0
            self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
            self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)

        def on_scan(self, msg):
            self.t_scan = time.monotonic()
            self.n_scan += 1

        def on_odom(self, msg):
            self.t_odom = time.monotonic()
            v = msg.twist.twist.linear
            w = msg.twist.twist.angular
            self.v = math.sqrt(v.x*v.x + v.y*v.y + v.z*v.z)
            self.w = math.sqrt(w.x*w.x + w.y*w.y + w.z*w.z)
            self.n_odom += 1

    rclpy.init()
    nodo = None
    try:
        nodo = Observador()
        fin = time.monotonic() + segundos
        while rclpy.ok() and time.monotonic() < fin:
            rclpy.spin_once(nodo, timeout_sec=0.1)
        pubs = len(nodo.get_publishers_info_by_topic('/cmd_vel'))
        salida = estado_sensores(ahora=time.monotonic(), t_scan=nodo.t_scan,
                                t_odom=nodo.t_odom, velocidad_lineal=nodo.v,
                                velocidad_angular=nodo.w, publicadores_cmd_vel=pubs,
                                edad_maxima=edad_maxima)
        salida.update({'tipo':'diagnostico_dfs_ros_pasivo',
                       'muestras_scan':nodo.n_scan, 'muestras_odom':nodo.n_odom,
                       'publica_cmd_vel':False, 'modifica_dfs':False})
        print(json.dumps(salida, ensure_ascii=False, indent=2))
        return 0 if salida['prechecks_pasivos_validos'] else 2
    finally:
        if nodo is not None:
            nodo.destroy_node()
        rclpy.shutdown()


def autoprueba():
    ok = estado_sensores(ahora=10., t_scan=9.9, t_odom=9.9,
                         velocidad_lineal=0., velocidad_angular=0., publicadores_cmd_vel=0)
    assert ok['prechecks_pasivos_validos']
    for cambios in ({'publicadores_cmd_vel':1}, {'t_scan':None},
                    {'velocidad_angular':float('nan')}, {'velocidad_lineal':0.1},
                    {'t_odom':8.0}):
        datos = dict(ahora=10., t_scan=9.9, t_odom=9.9,
                     velocidad_lineal=0., velocidad_angular=0., publicadores_cmd_vel=0)
        datos.update(cambios)
        assert not estado_sensores(**datos)['prechecks_pasivos_validos'], cambios
    print('OK: autoprueba del adaptador pasivo; ROS no iniciado')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument('--diagnostico', action='store_true')
    g.add_argument('--autoprueba', action='store_true')
    p.add_argument('--segundos', type=float, default=5.)
    p.add_argument('--edad-maxima', type=float, default=0.75)
    a = p.parse_args()
    if a.autoprueba:
        autoprueba()
    else:
        if not (math.isfinite(a.segundos) and 0 < a.segundos <= 30
                and math.isfinite(a.edad_maxima) and 0 < a.edad_maxima <= 5):
            p.error('Se requieren segundos (0,30] y edad-máxima (0,5]')
        raise SystemExit(ejecutar(a.segundos, a.edad_maxima))
