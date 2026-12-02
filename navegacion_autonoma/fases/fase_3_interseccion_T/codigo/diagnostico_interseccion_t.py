#!/usr/bin/env python3
"""Diagnóstico PASIVO de geometría para una T con pared frontal.

ROS 2 Jazzy / Gazebo Harmonic. Solo suscrito a /scan y /odom.
NO crea publicador de /cmd_vel y NO usa ground truth.

Reutiliza el detector de la fase 2; su estimación del borde lejano
requiere una pared frontal. NO utilizar este algoritmo para un cruce +.
"""
import argparse
import csv
import math
import time
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from soporte_integracion.detector_aperturas_v2 import (
    EstadoLado, analizar_lado, lectura_frontal,
)

# Umbrales PROVISIONALES solo de diagnóstico; revisar con medidas en Gazebo.
N_COINCIDENCIAS = 5
TOL_ALINEACION_M = 0.08
ANCHO_MIN = 0.45
ANCHO_MAX = 1.15
PERIODO_LOG = 1.0


def centro_relativo_lidar(estado, frente):
    """Centro longitudinal de abertura = (borde próximo + plano frontal)/2.

    Requiere el modelo T: la pared frontal delimita el borde lejano
    de ambas aberturas. Todo se mide respecto al LiDAR sobre eje +X.
    """
    if not estado.abierto or estado.estimacion is None or frente is None:
        return None
    borde = estado.estimacion.distancia_a_borde
    ancho = frente - borde
    if not (math.isfinite(borde) and math.isfinite(ancho)):
        return None
    if not (0 < borde < frente and ANCHO_MIN <= ancho <= ANCHO_MAX):
        return None
    return (borde + frente) / 2.0


def estimar_t(izq, der, frente):
    """Devuelve una estimación local solo si los dos centros son consistentes."""
    ci = centro_relativo_lidar(izq, frente)
    cd = centro_relativo_lidar(der, frente)
    if ci is None or cd is None:
        return None
    diferencia = abs(ci - cd)
    return {
        'centro_izq_lidar_m': ci,
        'centro_der_lidar_m': cd,
        'diferencia_m': diferencia,
        'centro_t_lidar_m': (ci + cd) / 2.0,
        'compatible': diferencia <= TOL_ALINEACION_M,
    }


class DiagnosticoT(Node):
    def __init__(self, salida):
        super().__init__('diagnostico_interseccion_t')
        self.estados = {lado: EstadoLado() for lado in ('izquierda', 'derecha')}
        self.racha = 0
        self.ultimo_log = 0.0
        self.ultimo_scan = None
        self.archivo = Path(salida)
        self.archivo.parent.mkdir(parents=True, exist_ok=True)
        self.fh = self.archivo.open('w', newline='', encoding='utf-8')
        self.csv = csv.DictWriter(self.fh, fieldnames=[
            'tiempo', 'frente_m', 'apertura_izq', 'apertura_der',
            'borde_izq_m', 'borde_der_m', 'centro_izq_m',
            'centro_der_m', 'diferencia_m', 'centro_t_m',
            'compatible', 'racha', 't_confirmada'
        ])
        self.csv.writeheader()
        self.create_subscription(LaserScan, '/scan', self.recibir, qos_profile_sensor_data)
        self.get_logger().info(
            'DIAGNOSTICO T PASIVO — solo /scan; SIN publicador de /cmd_vel. '
            'Modelo: dos aberturas laterales con pared frontal; '
            f'CSV={self.archivo}'
        )

    def recibir(self, scan):
        if not scan.ranges or not math.isfinite(scan.angle_increment) or scan.angle_increment <= 0:
            return
        if not math.isfinite(scan.range_max) or scan.range_max <= scan.range_min:
            return
        frente = lectura_frontal(scan)
        for lado in self.estados:
            analizar_lado(scan, lado, self.estados[lado], frente)
        izq, der = self.estados['izquierda'], self.estados['derecha']
        est = estimar_t(izq, der, frente)
        valida = est is not None and est['compatible']
        self.racha = self.racha + 1 if valida else 0
        confirmado = self.racha >= N_COINCIDENCIAS
        fila = {
            'tiempo': datetime.now().isoformat(timespec='milliseconds'),
            'frente_m': frente,
            'apertura_izq': int(izq.abierto),
            'apertura_der': int(der.abierto),
            'borde_izq_m': izq.estimacion.distancia_a_borde if izq.estimacion else None,
            'borde_der_m': der.estimacion.distancia_a_borde if der.estimacion else None,
            'centro_izq_m': est['centro_izq_lidar_m'] if est else None,
            'centro_der_m': est['centro_der_lidar_m'] if est else None,
            'diferencia_m': est['diferencia_m'] if est else None,
            'centro_t_m': est['centro_t_lidar_m'] if est else None,
            'compatible': int(valida), 'racha': self.racha,
            't_confirmada': int(confirmado),
        }
        self.csv.writerow(fila)
        self.fh.flush()
        ahora = time.monotonic()
        if confirmado and self.racha == N_COINCIDENCIAS or ahora - self.ultimo_log >= PERIODO_LOG:
            self.ultimo_log = ahora
            if est is None:
                msg = (f'T no estimable: izq={izq.abierto} der={der.abierto} '
                       f'frente={frente}; falta borde o lectura válida')
            else:
                msg = (f'T: C_izq={est["centro_izq_lidar_m"]:.3f} m, '
                       f'C_der={est["centro_der_lidar_m"]:.3f} m, '
                       f'diferencia={est["diferencia_m"]:.3f} m, '
                       f'P_long_LiDAR={est["centro_t_lidar_m"]:.3f} m; '
                       f'coherente={valida}; racha={self.racha}/{N_COINCIDENCIAS}; '
                       f'CONFIRMADA={confirmado}')
            self.get_logger().info(msg)

    def cerrar(self):
        if not self.fh.closed:
            self.fh.close()


def main():
    parser = argparse.ArgumentParser(description='Diagnóstico geométrico pasivo T')
    parser.add_argument('--csv', default=str(Path(__file__).resolve().parent /
                        'resultados_intersecciones' / 'diagnostico_t.csv'))
    args = parser.parse_args()
    rclpy.init()
    nodo = DiagnosticoT(args.csv)
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.cerrar()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
