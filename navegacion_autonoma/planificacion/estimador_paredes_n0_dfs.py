"""Estimacion angular conservadora para salida de N0.

No contiene nodos ROS ni publica velocidades. Analiza dos segmentos delanteros
LiDAR independientemente. No supone que 120/240 grados pertenezcan al pasillo.
La estimacion no constituye por si sola una prueba de espacio libre longitudinal.
"""
from __future__ import annotations
import math
from statistics import median

# Intervalos de busqueda INICIALES para el escenario posterior al cruce N0.
# Se validan geometricamente: no son garantia universal de pared.
IZQUIERDA = tuple(range(45, 91, 5))
DERECHA = tuple(range(270, 316, 5))
RANGO_LATERAL = (0.24, 0.58)   # m, parametros experimentales para pasillo M ~= 0.80
MIN_PUNTOS = 6
MIN_EXTENSION_X = 0.18       # m, no ajustar una recta casi vertical/local
TOL_RESIDUO = 0.035         # m, error de ajuste máximo robusto por pared
TOL_ACUERDO = math.radians(5)
MAX_INCLINACION = math.radians(15)


def _rayo(scan, grados):
    if not scan.ranges or not math.isfinite(scan.angle_increment) or scan.angle_increment <= 0:
        return None
    ang = math.radians(grados)
    idx = round((ang - scan.angle_min) / scan.angle_increment)
    if not 0 <= idx < len(scan.ranges):
        return None
    r = float(scan.ranges[idx])
    if not math.isfinite(r) or not float(scan.range_min) <= r <= float(scan.range_max):
        return None
    theta = float(scan.angle_min) + idx * float(scan.angle_increment)
    return r, theta


def _mediana_sector(scan, angulos, minimo=3):
    r = [_rayo(scan, a) for a in angulos]
    validos = [v[0] for v in r if v is not None]
    return median(validos) if len(validos) >= minimo else None


def _pared_detalle(scan, grados, lado):
    puntos = []
    for ang in grados:
        valor = _rayo(scan, ang)
        if valor is None:
            continue
        r, theta = valor
        x, y = r * math.cos(theta), r * math.sin(theta)
        if RANGO_LATERAL[0] <= lado * y <= RANGO_LATERAL[1] and x >= -0.03:
            puntos.append((x, y))
    if len(puntos) < MIN_PUNTOS:
        return None, "pocos_puntos"
    if max(p[0] for p in puntos) - min(p[0] for p in puntos) < MIN_EXTENSION_X:
        return None, "extension_longitudinal_insuficiente"
    # Theil-Sen: mediana de pendientes entre puntos con suficiente separación x.
    pendientes = [(y2-y1)/(x2-x1) for i,(x1,y1) in enumerate(puntos)
                  for x2,y2 in puntos[i+1:] if abs(x2-x1) >= 0.07]
    if len(pendientes) < 5:
        return None, "pendientes_insuficientes"
    m = median(pendientes)
    b = median(y - m*x for x,y in puntos)
    residuales = [abs(y-m*x-b) for x,y in puntos]
    if max(residuales) > TOL_RESIDUO:
        return None, "residuo_excesivo"
    alpha = math.atan(m)
    if abs(alpha) > MAX_INCLINACION:
        return None, "inclinacion_excesiva"
    # Separación estimada en el plano x=0 y coherencia con eje lateral.
    if not RANGO_LATERAL[0] <= lado*b <= RANGO_LATERAL[1]:
        return None, "intercepto_fuera_de_rango"
    return {'angulo_rad': alpha, 'intercepto_m': b, 'puntos': len(puntos),
            'residuo_max_m': max(residuales)}, None


def _pared(scan, grados, lado):
    """Mantiene la API previa para los ensayos de la fase 14.3C."""
    pared, _ = _pared_detalle(scan, grados, lado)
    return pared


def estimar_errores_paredes_detalle(scan):
    """Devuelve (lectura, motivo); lectura=None si la geometria no es verificable.

    Los motivos son identificadores diagnosticos, no una clasificacion de peligro.
    No cambia los umbrales ni el algoritmo de ajuste 14.3C.
    """
    li, motivo_li = _pared_detalle(scan, IZQUIERDA, +1)
    ld, motivo_ld = _pared_detalle(scan, DERECHA, -1)
    frente = _mediana_sector(scan, (358, 359, 0, 1, 2))
    if li is None:
        return None, 'pared_izquierda_' + motivo_li
    if ld is None:
        return None, 'pared_derecha_' + motivo_ld
    if frente is None:
        return None, 'frente_sin_mediana_valida'
    if abs(li['angulo_rad'] - ld['angulo_rad']) > TOL_ACUERDO:
        return None, 'desacuerdo_angular_paredes'
    izquierda = _mediana_sector(scan, (88, 89, 90, 91, 92))
    derecha = _mediana_sector(scan, (268, 269, 270, 271, 272))
    if izquierda is None:
        return None, 'lateral_izquierda_incompleto'
    if derecha is None:
        return None, 'lateral_derecha_incompleto'
    if not RANGO_LATERAL[0] <= izquierda <= RANGO_LATERAL[1]:
        return None, 'lateral_izquierda_fuera_de_rango'
    if not RANGO_LATERAL[0] <= derecha <= RANGO_LATERAL[1]:
        return None, 'lateral_derecha_fuera_de_rango'
    distancia_interceptos = abs(li['intercepto_m'] - ld['intercepto_m'])
    if not 0.60 <= distancia_interceptos <= 1.00:
        return None, 'ancho_interceptos_incompatible'
    alpha = (li['angulo_rad'] + ld['angulo_rad']) / 2
    return ((izquierda-derecha)/2, -alpha, frente, izquierda, derecha), None


def estimar_errores_paredes(scan):
    """API compatible: devuelve (ey, et, frente, izq, der) o None."""
    lectura, _ = estimar_errores_paredes_detalle(scan)
    return lectura
