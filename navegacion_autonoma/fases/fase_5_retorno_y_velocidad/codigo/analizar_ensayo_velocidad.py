#!/usr/bin/env python3
"""Calcula métricas y gráficos desde un CSV de ensayo de velocidad.

Los periodos LiDAR/odom usan sus stamps de simulación. Respuesta a comandos usa
solo tiempos monotónicos locales; no se resta entre dominios de reloj.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import statistics


def _floats(rows, key):
    values = []
    for row in rows:
        try:
            value = float(row.get(key, ''))
        except (TypeError, ValueError):
            continue
        if math.isfinite(value):
            values.append(value)
    return values


def frecuencia_hz(stamps):
    """Frecuencia media de stamps únicos y estrictamente crecientes."""
    unique = []
    for stamp in stamps:
        if not unique or stamp > unique[-1]:
            unique.append(stamp)
    intervals = [b-a for a, b in zip(unique, unique[1:]) if b > a]
    return (len(intervals) / (unique[-1]-unique[0])
            if intervals and unique[-1] > unique[0] else None)


def intervalos_comando(rows):
    times = []
    for row in rows:
        try:
            stamp = float(row['publicacion_comando_monotonica_s'])
        except (KeyError, TypeError, ValueError):
            continue
        if math.isfinite(stamp) and (not times or stamp > times[-1]):
            times.append(stamp)
    return [b-a for a, b in zip(times, times[1:]) if b > a]


def _respuesta_eventos(rows):
    events = []
    previous_target = None
    for row in rows:
        try:
            target = float(row['velocidad_solicitada_m_s'])
            command_t = float(row['publicacion_comando_monotonica_s'])
        except (KeyError, TypeError, ValueError):
            continue
        if not math.isfinite(target) or not math.isfinite(command_t):
            continue
        if previous_target is None or target != previous_target:
            if target > 0.0 or previous_target is not None:
                events.append((command_t, previous_target, target))
            previous_target = target
    measurements = []
    for command_t, previous, target in events:
        if target == 0 or (previous is not None and target < previous):
            kind = 'desaceleracion'
        else:
            kind = 'aceleracion'
        if previous is None:
            previous = 0.0
        threshold = previous + .9 * (target-previous)
        response = None
        crossing_row = None
        for row in rows:
            try:
                odom_t = float(row['recepcion_odom_monotonica_s'])
                speed = float(row['velocidad_lineal_medida_m_s'])
            except (KeyError, TypeError, ValueError):
                continue
            if odom_t < command_t or not math.isfinite(speed):
                continue
            reached = speed >= threshold if target > previous else speed <= threshold
            if reached:
                response = max(0.0, odom_t-command_t)
                crossing_row = row
                break
        displacement_response = None
        try:
            before = [row for row in rows
                      if row.get('recepcion_odom_monotonica_s')
                      and float(row['recepcion_odom_monotonica_s']) <= command_t
                      and row.get('posicion_longitudinal_m')]
            if before and crossing_row is not None:
                displacement_response = (
                    float(crossing_row['posicion_longitudinal_m'])
                    - float(before[-1]['posicion_longitudinal_m']))
        except (TypeError, ValueError, KeyError):
            displacement_response = None
        measurements.append({'tipo': kind, 'desde_m_s': previous,
                             'hacia_m_s': target,
                             'tiempo_respuesta_observable_s': response,
                             'desplazamiento_hasta_respuesta_m': displacement_response,
                             'umbral_90_porciento_m_s': threshold})
    return measurements


def calcular_metricas(rows):
    if not rows:
        raise ValueError('CSV sin filas de datos')
    scan_frequency = frecuencia_hz(_floats(rows, 'stamp_scan_s'))
    odom_frequency = frecuencia_hz(_floats(rows, 'stamp_odom_s'))
    command_intervals = intervalos_comando(rows)
    speeds = _floats(rows, 'velocidad_lineal_medida_m_s')
    moving_speeds = []
    for row in rows:
        try:
            if float(row['velocidad_solicitada_m_s']) > 0:
                value = float(row['velocidad_lineal_medida_m_s'])
                if math.isfinite(value):
                    moving_speeds.append(value)
        except (KeyError, TypeError, ValueError):
            continue
    lateral = _floats(rows, 'posicion_transversal_m')
    yaws = _floats(rows, 'desviacion_yaw_desde_inicio_rad')
    displacements = _floats(rows, 'posicion_longitudinal_m')
    responses = _respuesta_eventos(rows)
    accelerations = [event for event in responses if event['tipo'] == 'aceleracion']
    decelerations = [event for event in responses if event['tipo'] == 'desaceleracion']
    stop_row = None
    previous_target = None
    for row in rows:
        try:
            target = float(row.get('velocidad_solicitada_m_s', ''))
        except (TypeError, ValueError):
            continue
        if target == 0.0 and previous_target is not None and previous_target > 0.0:
            stop_row = row
            break
        previous_target = target
    braking_distance = None
    if stop_row is not None:
        try:
            t0 = float(stop_row['publicacion_comando_monotonica_s'])
            preceding = [r for r in rows if r.get('recepcion_odom_monotonica_s')
                         and float(r['recepcion_odom_monotonica_s']) <= t0
                         and r.get('posicion_longitudinal_m')]
            rested = [r for r in rows if r.get('estado') == 'PARADA_CONFIRMADA'
                      and r.get('posicion_longitudinal_m')]
            if preceding and rested:
                braking_distance = (float(rested[-1]['posicion_longitudinal_m'])
                                    - float(preceding[-1]['posicion_longitudinal_m']))
        except (TypeError, ValueError, KeyError):
            braking_distance = None
    rest_confirmed = any(row.get('estado') == 'PARADA_CONFIRMADA' for row in rows)
    return {
        'frecuencia_lidar_hz': scan_frequency,
        'frecuencia_odometria_hz': odom_frequency,
        'intervalo_comandos_promedio_s': (statistics.mean(command_intervals)
                                           if command_intervals else None),
        'velocidad_lineal_media_m_s': statistics.mean(speeds) if speeds else None,
        'velocidad_media_con_consigna_de_avance_m_s': (
            statistics.mean(moving_speeds) if moving_speeds else None),
        'tiempos_respuesta_observable': responses,
        'tiempo_aceleracion_observable_s': (
            accelerations[0]['tiempo_respuesta_observable_s'] if accelerations else None),
        'tiempos_desaceleracion_observable_s': [
            event['tiempo_respuesta_observable_s'] for event in decelerations],
        'desplazamientos_durante_cambios_m': [
            event['desplazamiento_hasta_respuesta_m'] for event in responses],
        'desplazamiento_frenado_m': braking_distance,
        'desviacion_lateral_maxima_m': max((abs(x) for x in lateral), default=None),
        'desviacion_angular_maxima_rad': max((abs(x) for x in yaws), default=None),
        'desviacion_lateral_media_absoluta_m': (
            statistics.mean(abs(x) for x in lateral) if lateral else None),
        'desviacion_angular_media_absoluta_rad': (
            statistics.mean(abs(x) for x in yaws) if yaws else None),
        'avance_final_m': displacements[-1] if displacements else None,
        'reposo_confirmado': rest_confirmed,
        'interpretacion_respuesta': (
            'Incluye latencias de muestreo, ejecución, comunicación y respuesta física; '
            'no es retardo puro del puente.'),
        'dominios_reloj': {
            'frecuencias_sensor': 'stamps de encabezado de /scan y /odom',
            'intervalos_y_respuesta': 'time.monotonic local',
            'no_se_restan_relojes_distintos': True,
        },
    }


def generar_graficas(rows, destino):
    import matplotlib.pyplot as plt

    monotonic = []
    for row in rows:
        try:
            monotonic.append(float(row['reloj_monotonico_s']))
        except (KeyError, TypeError, ValueError):
            monotonic.append(float('nan'))
    base = next((value for value in monotonic if math.isfinite(value)), 0.0)
    x = [value-base if math.isfinite(value) else float('nan') for value in monotonic]
    n = len(rows)
    front = []
    for row in rows:
        raw = row.get('distancia_frontal_m') or row.get('limite_inferior_frontal_m')
        try:
            front.append(float(raw))
        except (TypeError, ValueError):
            front.append(float('nan'))
    # Las series del CSV pueden tener campos vacíos; conservar una fila por tiempo.
    def series(key):
        out = []
        for row in rows:
            try:
                value = float(row.get(key, ''))
            except (TypeError, ValueError):
                value = float('nan')
            out.append(value)
        return out
    fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    axes[0].plot(x, series('velocidad_solicitada_m_s'), label='solicitada')
    axes[0].plot(x, series('velocidad_lineal_medida_m_s'), label='odometría')
    axes[0].set_ylabel('velocidad (m/s)'); axes[0].legend(); axes[0].grid(True)
    axes[1].plot(x, series('posicion_longitudinal_m'))
    axes[1].set_ylabel('avance (m)'); axes[1].grid(True)
    axes[2].plot(x, front)
    axes[2].set_ylabel('frente / cota (m)'); axes[2].set_xlabel('tiempo monotónico desde inicio (s)')
    axes[2].grid(True)
    fig.tight_layout()
    fig.savefig(destino, dpi=140)
    plt.close(fig)


def cargar_csv(path):
    with Path(path).open(newline='', encoding='utf-8') as stream:
        return list(csv.DictReader(stream))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path)
    parser.add_argument('--graficas', type=Path,
                        help='PNG de velocidad, avance y distancia frontal')
    args = parser.parse_args(argv)
    try:
        rows = cargar_csv(args.csv)
        metrics = calcular_metricas(rows)
        if args.graficas:
            generar_graficas(rows, args.graficas)
        print(json.dumps(metrics, indent=2, ensure_ascii=False))
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
