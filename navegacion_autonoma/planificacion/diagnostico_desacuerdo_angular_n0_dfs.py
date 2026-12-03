#!/usr/bin/env python3
"""Diagnóstico PASIVO de paredes en N0: no crea publicador /cmd_vel.

Utiliza las mismas funciones de estimación del controlador (versión instalada)
y registra ambos ajustes y su acuerdo angular en cada barrido real.
"""
from __future__ import annotations

import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
import time
from typing import Any

from estimador_paredes_n0_dfs import (
    IZQUIERDA, DERECHA, MIN_PUNTOS, MIN_EXTENSION_X, RANGO_LATERAL,
    TOL_ACUERDO, TOL_RESIDUO, MAX_INCLINACION,
    _rayo, _mediana_sector, _pared, estimar_errores_paredes,
)


CAMPOS = (
    'tiempo_s', 'stamp_ros_s', 'resultado', 'motivo',
    'alpha_izq_grados', 'alpha_der_grados', 'desacuerdo_grados',
    'puntos_izq', 'puntos_der', 'extension_x_izq_m', 'extension_x_der_m',
    'residuo_max_izq_m', 'residuo_max_der_m',
    'intercepto_izq_m', 'intercepto_der_m', 'ancho_interceptos_m',
    'lateral_izq_m', 'lateral_der_m', 'frente_m',
    'ey_m', 'et_grados',
)


def _redondear(x: Any, n: int = 6) -> float | None:
    return round(float(x), n) if x is not None and math.isfinite(float(x)) else None


def diagnosticar_pared(scan: Any, grados: tuple[int, ...], lado: int) -> dict[str, Any]:
    """Observa cada criterio de _pared sin modificar el estimador original."""
    from statistics import median

    puntos = []
    for ang in grados:
        lectura = _rayo(scan, ang)
        if lectura is None:
            continue
        r, theta = lectura
        x, y = r * math.cos(theta), r * math.sin(theta)
        if RANGO_LATERAL[0] <= lado * y <= RANGO_LATERAL[1] and x >= -0.03:
            puntos.append((x, y))

    d: dict[str, Any] = {
        'puntos': len(puntos), 'extension_x_m': None,
        'residuo_max_m': None, 'angulo_rad': None, 'intercepto_m': None,
        'motivo': 'indeterminado',
    }
    if len(puntos) < MIN_PUNTOS:
        d['motivo'] = 'puntos_insuficientes'
        return d
    extension = max(x for x, _ in puntos) - min(x for x, _ in puntos)
    d['extension_x_m'] = extension
    if extension < MIN_EXTENSION_X:
        d['motivo'] = 'extension_x_insuficiente'
        return d
    pendientes = [
        (y2 - y1) / (x2 - x1)
        for i, (x1, y1) in enumerate(puntos)
        for x2, y2 in puntos[i + 1:]
        if abs(x2 - x1) >= 0.07
    ]
    if len(pendientes) < 5:
        d['motivo'] = 'pares_pendiente_insuficientes'
        return d
    m = median(pendientes)
    b = median(y - m * x for x, y in puntos)
    residuo = max(abs(y - m * x - b) for x, y in puntos)
    alpha = math.atan(m)
    d.update(residuo_max_m=residuo, angulo_rad=alpha, intercepto_m=b)
    if residuo > TOL_RESIDUO:
        d['motivo'] = 'residuo_excesivo'
    elif abs(alpha) > MAX_INCLINACION:
        d['motivo'] = 'inclinacion_excesiva'
    elif not RANGO_LATERAL[0] <= lado * b <= RANGO_LATERAL[1]:
        d['motivo'] = 'intercepto_fuera_de_rango'
    else:
        d['motivo'] = 'valida'
    return d


def evaluar_barrido(scan: Any, tiempo_s: float = 0.0) -> dict[str, Any]:
    izq = diagnosticar_pared(scan, IZQUIERDA, +1)
    der = diagnosticar_pared(scan, DERECHA, -1)
    # Se vuelve a consultar el estimador de producción. El diagnóstico NO
    # reemplaza su decisión ni pretende autorizar movimiento.
    lectura = estimar_errores_paredes(scan)
    li, ld = _pared(scan, IZQUIERDA, +1), _pared(scan, DERECHA, -1)
    frente = _mediana_sector(scan, (358, 359, 0, 1, 2))
    lateral_i = _mediana_sector(scan, (88, 89, 90, 91, 92))
    lateral_d = _mediana_sector(scan, (268, 269, 270, 271, 272))

    acuerdo = None
    if li is not None and ld is not None:
        acuerdo = math.degrees(abs(li['angulo_rad'] - ld['angulo_rad']))

    if lectura is not None:
        motivo = 'valida'
    elif izq['motivo'] != 'valida':
        motivo = 'pared_izquierda_' + izq['motivo']
    elif der['motivo'] != 'valida':
        motivo = 'pared_derecha_' + der['motivo']
    elif frente is None:
        motivo = 'frente_no_verificable'
    elif acuerdo is not None and acuerdo > math.degrees(TOL_ACUERDO):
        motivo = 'desacuerdo_angular_paredes'
    elif lateral_i is None or lateral_d is None:
        motivo = 'lateral_sin_lectura'
    elif not (RANGO_LATERAL[0] <= lateral_i <= RANGO_LATERAL[1] and
              RANGO_LATERAL[0] <= lateral_d <= RANGO_LATERAL[1]):
        motivo = 'lateral_fuera_de_rango'
    elif li is not None and ld is not None and not (0.60 <= abs(li['intercepto_m'] - ld['intercepto_m']) <= 1.00):
        motivo = 'ancho_interceptos_incompatible'
    else:
        motivo = 'rechazo_no_clasificado'

    stamp = getattr(getattr(scan, 'header', None), 'stamp', None)
    stamp_s = getattr(stamp, 'sec', None)
    if stamp_s is not None:
        stamp_s += getattr(stamp, 'nanosec', 0) / 1e9

    def campo(diag, clave):
        return _redondear(diag[clave])

    return {
        'tiempo_s': _redondear(tiempo_s, 3), 'stamp_ros_s': _redondear(stamp_s, 3),
        'resultado': 'valido' if lectura is not None else 'rechazado', 'motivo': motivo,
        'alpha_izq_grados': _redondear(math.degrees(izq['angulo_rad']) if izq['angulo_rad'] is not None else None, 3),
        'alpha_der_grados': _redondear(math.degrees(der['angulo_rad']) if der['angulo_rad'] is not None else None, 3),
        'desacuerdo_grados': _redondear(acuerdo, 3),
        'puntos_izq': izq['puntos'], 'puntos_der': der['puntos'],
        'extension_x_izq_m': campo(izq, 'extension_x_m'),
        'extension_x_der_m': campo(der, 'extension_x_m'),
        'residuo_max_izq_m': campo(izq, 'residuo_max_m'),
        'residuo_max_der_m': campo(der, 'residuo_max_m'),
        'intercepto_izq_m': campo(izq, 'intercepto_m'),
        'intercepto_der_m': campo(der, 'intercepto_m'),
        'ancho_interceptos_m': _redondear(abs(li['intercepto_m'] - ld['intercepto_m']) if li is not None and ld is not None else None),
        'lateral_izq_m': _redondear(lateral_i),
        'lateral_der_m': _redondear(lateral_d),
        'frente_m': _redondear(frente),
        'ey_m': _redondear(lectura[0] if lectura is not None else None),
        'et_grados': _redondear(math.degrees(lectura[1]) if lectura is not None else None, 3),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description='Diagnóstico LiDAR pasivo de desacuerdos angulares en N0; no mueve el robot.')
    parser.add_argument('--max-segundos', type=float, default=20.0)
    parser.add_argument('--salida', type=Path, required=True, help='Ruta CSV; el resumen se guarda junto a este archivo como *_resumen.json')
    parser.add_argument('--tema-scan', default='/scan')
    args = parser.parse_args()
    if args.max_segundos <= 0:
        parser.error('--max-segundos debe ser positivo')

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    args.salida.parent.mkdir(parents=True, exist_ok=True)
    resumen_ruta = args.salida.with_name(args.salida.stem + '_resumen.json')
    rclpy.init()
    nodo = Node('diagnostico_desacuerdo_angular_n0_dfs')
    inicio = time.monotonic()
    motivos: Counter[str] = Counter()
    cantidad = 0
    max_acuerdo = None
    ejemplos = []
    ultimo_log = 0.0
    try:
        with args.salida.open('w', newline='', encoding='utf-8') as f:
            escritor = csv.DictWriter(f, fieldnames=CAMPOS)
            escritor.writeheader()

            def recibir(scan: LaserScan) -> None:
                nonlocal cantidad, max_acuerdo, ultimo_log
                registro = evaluar_barrido(scan, time.monotonic() - inicio)
                escritor.writerow(registro)
                f.flush()
                cantidad += 1
                motivos[registro['motivo']] += 1
                delta = registro['desacuerdo_grados']
                if delta is not None:
                    max_acuerdo = delta if max_acuerdo is None else max(max_acuerdo, delta)
                if registro['resultado'] == 'rechazado' and len(ejemplos) < 12:
                    ejemplos.append({k: registro[k] for k in (
                        'tiempo_s', 'motivo', 'alpha_izq_grados',
                        'alpha_der_grados', 'desacuerdo_grados',
                        'puntos_izq', 'puntos_der',
                        'residuo_max_izq_m', 'residuo_max_der_m')})
                ahora = time.monotonic()
                if ahora - ultimo_log >= 2:
                    nodo.get_logger().info(
                        f"barridos={cantidad} ultimo={registro['motivo']} "
                        f"alpha_i={registro['alpha_izq_grados']}° "
                        f"alpha_d={registro['alpha_der_grados']}° "
                        f"delta={delta}°")
                    ultimo_log = ahora

            sub = nodo.create_subscription(LaserScan, args.tema_scan, recibir, qos_profile_sensor_data)
            nodo.get_logger().info('MONITOR PASIVO: solo suscribe /scan; no publica /cmd_vel')
            while rclpy.ok() and time.monotonic() - inicio < args.max_segundos:
                rclpy.spin_once(nodo, timeout_sec=0.1)
    except KeyboardInterrupt:
        nodo.get_logger().info('Interrupcion solicitada; guardando evidencia parcial')
    finally:
        resumen = {
            'tipo': 'diagnostico_desacuerdo_angular_n0_dfs',
            'movimiento_autorizado': False,
            'barridos': cantidad,
            'validos': motivos['valida'],
            'rechazados': cantidad - motivos['valida'],
            'motivos': dict(motivos),
            'max_desacuerdo_grados': max_acuerdo,
            'umbral_desacuerdo_grados': round(math.degrees(TOL_ACUERDO), 3),
            'ejemplos_rechazo': ejemplos,
            'csv': str(args.salida),
            'advertencia': 'Es un diagnóstico de LiDAR: no modifica ni valida decisiones DFS ni autoriza movimiento.',
        }
        resumen_ruta.write_text(json.dumps(resumen, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        print(json.dumps(resumen, ensure_ascii=False, indent=2))
        print('CSV:', args.salida)
        print('RESUMEN:', resumen_ruta)
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if cantidad > 0 else 2


if __name__ == '__main__':
    raise SystemExit(main())
