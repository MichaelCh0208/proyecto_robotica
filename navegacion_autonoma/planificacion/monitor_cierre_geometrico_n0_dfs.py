#!/usr/bin/env python3
"""Paso 14.8: diagnóstico PASIVO del cierre geométrico visible en N0.

No publica /cmd_vel; no registra nodos/aristas DFS. No certifica transitabilidad
ni descarta aberturas fuera de los sectores LiDAR observados.
"""
import argparse
import json
import math
import statistics
import time
from pathlib import Path

SECTORES = {'izquierda': (25, 85), 'derecha': (275, 335)}
CALIBRACION = {'izquierda': (70, 110), 'derecha': (250, 290)}
N_CONFIRMACIONES = 5
MAX_EDAD = .70
UMBRAL_FRENTE = .58
TOL_MODELO = .08
ANOMALIA = .20
MIN_MUESTRAS_SECTOR = 12
MIN_COMPATIBLES_SECTOR = 10
MAX_FRACCION_INDETERMINADA = .25
REPOSO_V = .005
REPOSO_W = .02


def rayos(scan, a, b):
    for i, r in enumerate(scan.ranges):
        ang = math.degrees(scan.angle_min + i * scan.angle_increment) % 360
        if a <= ang <= b:
            yield ang, float(r)


def valido(scan, r):
    return math.isfinite(r) and scan.range_min <= r <= scan.range_max


def medir_frente(scan):
    vs = [r for a, r in rayos(scan, 0, 3) if valido(scan, r)]
    vs += [r for a, r in rayos(scan, 357, 360) if valido(scan, r)]
    return statistics.median(vs) if vs else None


def medir_lateral(scan, lado):
    a, b = CALIBRACION[lado]
    vs = [r * abs(math.sin(math.radians(ang))) for ang, r in rayos(scan, a, b)
          if valido(scan, r) and .25 <= r * abs(math.sin(math.radians(ang))) <= .65]
    return statistics.median(vs) if len(vs) >= 6 else None


def diagnosticar(scan):
    """Compara cada rayo con el PRIMER obstáculo predicho (pared lateral o frontal).

    No extrapola segmentos tras la oclusión frontal. Los umbrales son provisionales
    y el resultado se interpreta siempre como candidato de geometría *visible*.
    """
    if not scan.ranges or not math.isfinite(scan.angle_increment) or scan.angle_increment <= 0:
        return {'valido': False, 'razon': 'scan_invalido'}
    if not math.isfinite(scan.range_max) or scan.range_max <= scan.range_min:
        return {'valido': False, 'razon': 'rango_scan_invalido'}
    frente = medir_frente(scan)
    if frente is None or not 0 < frente <= UMBRAL_FRENTE:
        return {'valido': False, 'razon': 'frente_ausente_o_fuera_de_permanencia', 'frente_m': frente}
    lados = {}
    for lado, (a, b) in SECTORES.items():
        d = medir_lateral(scan, lado)
        if d is None:
            return {'valido': False, 'razon': f'pared_{lado}_no_estimable', 'frente_m': frente}
        conteo = {'compatible_lateral': 0, 'compatible_frontal': 0, 'abertura_candidata': 0,
                  'indeterminado': 0, 'total': 0}
        for ang, r in rayos(scan, a, b):
            conteo['total'] += 1
            rad = math.radians(ang)
            lateral = d / abs(math.sin(rad)) if abs(math.sin(rad)) > 1e-9 else math.inf
            frontal = frente / math.cos(rad) if math.cos(rad) > 1e-9 else math.inf
            esperado = min(lateral, frontal)
            pared = 'lateral' if lateral <= frontal else 'frontal'
            if not (scan.range_min < esperado < scan.range_max - .10):
                conteo['indeterminado'] += 1
            elif valido(scan, r) and abs(r - esperado) <= TOL_MODELO:
                conteo[f'compatible_{pared}'] += 1
            elif (math.isinf(r) and r > 0) or (valido(scan, r) and r - esperado > ANOMALIA):
                conteo['abertura_candidata'] += 1
            else:
                conteo['indeterminado'] += 1
        conteo['pared_m'] = round(d, 6)
        conteo['compatible_total'] = conteo['compatible_lateral'] + conteo['compatible_frontal']
        lados[lado] = conteo
    if any(x['abertura_candidata'] for x in lados.values()):
        return {'valido': False, 'razon': 'indicio_de_discontinuidad', 'frente_m': frente, 'lados': lados}
    for lado, x in lados.items():
        if (x['total'] < MIN_MUESTRAS_SECTOR or
                x['compatible_total'] < MIN_COMPATIBLES_SECTOR or
                x['indeterminado'] / x['total'] > MAX_FRACCION_INDETERMINADA or
                x['compatible_lateral'] < 8 or x['compatible_frontal'] < 2):
            return {'valido': False, 'razon': f'cobertura_insuficiente_{lado}', 'frente_m': frente, 'lados': lados}
    return {'valido': True, 'razon': 'geometria_visible_compatible', 'frente_m': frente, 'lados': lados}


def actualizar(racha, resultado, en_reposo, fresco):
    return racha + 1 if resultado['valido'] and en_reposo and fresco else 0


def main():
    p = argparse.ArgumentParser(description='Monitor pasivo de cierre geométrico visible N0')
    p.add_argument('--salida', required=True)
    p.add_argument('--max-segundos', type=float, default=20.)
    p.add_argument('--sesion', default='laberinto-005')
    args = p.parse_args()
    if not 0 < args.max_segundos <= 120:
        p.error('max-segundos debe estar entre 0 y 120')

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry

    class Nodo(Node):
        def __init__(self):
            super().__init__('monitor_cierre_geometrico_n0_dfs')
            self.scan = self.odom = None
            self.tscan = self.todom = 0.
            self.seq_scan = self.procesado = 0
            self.racha = 0
            self.total = 0
            self.ultima = None
            self.rechazos = {}
            self.pose_inicio = None
            self.pose_final = None
            self.create_subscription(LaserScan, '/scan', self.cb_scan, qos_profile_sensor_data)
            self.create_subscription(Odometry, '/odom', self.cb_odom, qos_profile_sensor_data)
            self.get_logger().info('SOLO PASIVO: /scan y /odom; sin publicador /cmd_vel')
        def cb_scan(self, msg):
            self.scan = msg
            self.tscan = time.monotonic()
            self.seq_scan += 1
        def cb_odom(self, msg):
            self.odom = msg
            self.todom = time.monotonic()
            pos = msg.pose.pose.position
            self.pose_final = [pos.x, pos.y]
            if self.pose_inicio is None:
                self.pose_inicio = self.pose_final[:]
        def paso(self):
            if self.seq_scan == self.procesado or self.scan is None:
                return
            self.procesado = self.seq_scan
            self.total += 1
            fresco = (self.odom is not None and time.monotonic() - self.tscan <= MAX_EDAD
                      and time.monotonic() - self.todom <= MAX_EDAD)
            tw = self.odom.twist.twist if self.odom is not None else None
            reposo = (tw is not None and math.isfinite(tw.linear.x)
                      and math.isfinite(tw.angular.z) and abs(tw.linear.x) <= REPOSO_V
                      and abs(tw.angular.z) <= REPOSO_W)
            estable = (self.pose_inicio is not None and self.pose_final is not None
                      and math.dist(self.pose_inicio, self.pose_final) <= .01)
            if not fresco or not reposo or not estable:
                self.ultima = {'valido': False, 'razon': 'sensores_obsoletos_movimiento_o_deriva'}
            else:
                self.ultima = diagnosticar(self.scan)
            self.racha = actualizar(self.racha, self.ultima, reposo and estable, fresco)
            if not self.ultima['valido']:
                causa = self.ultima['razon']
                self.rechazos[causa] = self.rechazos.get(causa, 0) + 1

    rclpy.init()
    nodo = Nodo()
    inicio = time.monotonic()
    estado = 'indeterminado'
    try:
        while rclpy.ok() and time.monotonic() - inicio < args.max_segundos:
            rclpy.spin_once(nodo, timeout_sec=.05)
            nodo.paso()
            if nodo.racha >= N_CONFIRMACIONES:
                estado = 'cierre_geometrico_visible_candidato'
                break
    except KeyboardInterrupt:
        estado = 'interrumpido'
    finally:
        datos = {
            'tipo': 'diagnostico_pasivo_cierre_geometrico', 'sesion_referencial': args.sesion,
            'estado': estado, 'barridos_procesados': nodo.total,
            'racha_valida': nodo.racha, 'requeridos': N_CONFIRMACIONES,
            'ultima_evaluacion': nodo.ultima, 'rechazos': nodo.rechazos,
            'pose_inicio_xy': nodo.pose_inicio, 'pose_final_xy': nodo.pose_final,
            'publica_cmd_vel': False, 'autoriza_movimiento': False,
            'registra_nodo_dfs': False, 'registra_arista_dfs': False,
            'advertencia': 'Solo confirma la geometria VISIBLE de los sectores evaluados; no prueba ausencia global de aberturas ni valida llegada DFS.'
        }
        ruta = Path(args.salida)
        ruta.parent.mkdir(parents=True, exist_ok=True)
        ruta.write_text(json.dumps(datos, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        print(json.dumps(datos, ensure_ascii=False, indent=2))
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
