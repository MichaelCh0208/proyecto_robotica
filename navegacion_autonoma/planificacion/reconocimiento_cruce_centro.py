"""Reconocimiento geométrico ROS-free de un cruce + observado desde el centro.

Reutiliza la interpretación de rayos y frente de Fase 4, pero no aplica
``borde_proximo``: ese detector requiere un pasillo de aproximación con las
paredes laterales visibles, condición que no existe una vez dentro del cruce.
"""
from __future__ import annotations

from collections import deque
import math
import statistics
import sys
from pathlib import Path

CONTROL = Path(__file__).resolve().parents[1] / 'control'
if str(CONTROL) not in sys.path:
    sys.path.insert(0, str(CONTROL))

from soporte_integracion.geometria_cruce import frontal, rango_valido, rayos
try:
    from .preflight_ros import scan_valido
except ImportError:
    from preflight_ros import scan_valido

# Criterios ya usados por Fase 4: confirmación consecutiva, ancho del pasillo,
# tolerancia entre bordes, centrado y continuidad frontal.
MUESTRAS = 5
ANCHO_MIN_M = .45
ANCHO_MAX_M = 1.20
TOL_BORDES_M = .08
TOL_CENTRO_M = .025
TOL_ESTABILIDAD_M = .05
CONTINUIDAD_MIN_M = 1.0
MIN_PUNTOS_BORDE = 5
SEMI_CONO_GRADOS = 3.0  # Sector frontal de Fase 4 (±3°), rotado a cada eje.
OFFSET_LIDAR_X = -.035  # OFFSET_LIDAR_X de aproximacion_cruce_cuatro_direcciones.py

# Pares de segmentos que delimitan el cruce vistos desde el centro. Cada par
# se estima proyectando los primeros retornos LiDAR al plano local.
_SEGMENTOS = {
    'borde_x_derecho': (((45., 85.), (275., 315.)), 'x'),
    'borde_x_izquierdo': (((95., 135.), (225., 265.)), 'x'),
    'borde_y_norte': (((10., 40.), (140., 170.)), 'y'),
    'borde_y_sur': (((190., 220.), (320., 350.)), 'y'),
}
_EJES = {'frente': 0., 'izquierda': 90., 'atras': 180., 'derecha': 270.}


def centro_robot_desde_lidar(centro_lidar_xy):
    """Transforma coordenadas relativas al LiDAR a base_link."""
    x, y = centro_lidar_xy
    return (float(x) + OFFSET_LIDAR_X, float(y))


def centrado_en_robot(centro_robot_xy):
    return (abs(centro_robot_xy[0]) <= TOL_CENTRO_M
            and abs(centro_robot_xy[1]) <= TOL_CENTRO_M)


def _medir_borde(scan, sectores, eje):
    resultados = []
    detalle = []
    for sector in sectores:
        valores = []
        for angulo, distancia in rayos(scan, sector):
            if not rango_valido(scan, distancia):
                continue
            rad = math.radians(angulo)
            x = distancia * math.cos(rad)
            y = distancia * math.sin(rad)
            valores.append(x if eje == 'x' else y)
        if len(valores) < MIN_PUNTOS_BORDE:
            return None, {
                'valido': False, 'puntos': len(valores),
                'motivo': 'muestras_de_borde_insuficientes',
            }
        centro = statistics.median(valores)
        dispersion = statistics.median(abs(v - centro) for v in valores)
        if dispersion > TOL_BORDES_M:
            return None, {
                'valido': False, 'puntos': len(valores),
                'dispersion_m': dispersion, 'motivo': 'borde_no_lineal_o_ambiguo',
            }
        resultados.append(centro)
        detalle.append({'puntos': len(valores), 'coordenada_m': centro,
                        'dispersion_m': dispersion})
    if abs(resultados[0] - resultados[1]) > TOL_BORDES_M:
        return None, {
            'valido': False, 'segmentos': detalle,
            'motivo': 'segmentos_opuestos_no_coinciden',
        }
    return statistics.median(resultados), {
        'valido': True, 'segmentos': detalle,
        'coordenada_m': statistics.median(resultados),
    }


def _estado_rayo(scan, distancia):
    if math.isinf(distancia) and distancia > 0:
        return 'sin_retorno'
    if not rango_valido(scan, distancia):
        return 'medicion_invalida'
    return 'retorno_finito'


def _evidencia_eje(scan, eje):
    centro = _EJES[eje]
    rayos_eje = []
    for angulo, distancia in rayos(scan, (0., 360.)):
        delta = abs((angulo - centro + 180.) % 360. - 180.)
        if delta <= SEMI_CONO_GRADOS:
            estado = _estado_rayo(scan, distancia)
            despejado = (
                (estado == 'sin_retorno'
                 and scan.range_max >= CONTINUIDAD_MIN_M)
                or (estado == 'retorno_finito'
                    and distancia >= CONTINUIDAD_MIN_M)
            )
            rayos_eje.append((angulo, estado, despejado))
    rayos_eje.sort(key=lambda item: (item[0] - centro) % 360.)
    extendido = rayos_eje + [
        (angulo + 360., estado, despejado)
        for angulo, estado, despejado in rayos_eje
    ] if rayos_eje else []
    racha = mayor = 0
    for _, _, despejado in extendido:
        racha = racha + 1 if despejado else 0
        mayor = max(mayor, racha)
    mayor = min(mayor, len(rayos_eje))
    estados = [estado for _, estado, _ in rayos_eje]
    if not rayos_eje or any(s == 'medicion_invalida' for s in estados):
        estado_eje = 'mediciones_invalidas'
    elif mayor >= MUESTRAS:
        estado_eje = ('apertura_con_retorno_finito'
                      if 'retorno_finito' in estados
                      else 'sin_retorno_dentro_del_alcance')
    else:
        estado_eje = 'bloqueado_o_continuidad_insuficiente'
    return {
        'estado': estado_eje, 'rayos_en_cono': len(rayos_eje),
        'racha_despejada': mayor,
        'continuidad_minima_m': CONTINUIDAD_MIN_M,
        'alcance_maximo_m': float(scan.range_max),
        'apertura_confirmada': mayor >= MUESTRAS,
    }


def evaluar_geometria_cruce_centro(scan):
    """Evalúa un scan centrado; +inf significa no-retorno, nunca 3.5 m."""
    try:
        if (not math.isfinite(scan.range_min) or not math.isfinite(scan.range_max)
                or scan.range_min < 0 or scan.range_max <= scan.range_min
                or not math.isfinite(scan.angle_increment)
                or scan.angle_increment <= 0):
            return {'valido': False, 'motivo': 'estructura_lidar_invalida'}
        for valor in scan.ranges:
            r = float(valor)
            if (math.isnan(r) or r == -math.inf
                    or (math.isfinite(r)
                        and not scan.range_min <= r <= scan.range_max)):
                return {'valido': False, 'motivo': 'medicion_lidar_invalida'}
        if not scan_valido(scan.ranges, scan.range_min, scan.range_max,
                           scan.angle_increment):
            return {'valido': False, 'motivo': 'estructura_lidar_invalida'}
        if (not math.isfinite(scan.angle_min) or len(scan.ranges) < 180
                or len(scan.ranges) * scan.angle_increment
                < 2. * math.pi - 2. * scan.angle_increment):
            return {'valido': False, 'motivo': 'cobertura_lidar_insuficiente'}
        aperturas = {eje: _evidencia_eje(scan, eje) for eje in _EJES}
        frente = frontal(scan)
        if frente is None:
            frente_estado = 'sin_medicion_frontal_valida'
        elif math.isinf(frente):
            frente_estado = ('sin_retorno_dentro_del_alcance'
                             if scan.range_max >= CONTINUIDAD_MIN_M
                             else 'alcance_maximo_insuficiente')
        elif frente >= CONTINUIDAD_MIN_M:
            frente_estado = 'apertura_frontal_con_retorno_finito'
        else:
            frente_estado = 'obstaculo_frontal_o_continuidad_insuficiente'

        bordes = {}
        for nombre, (sectores, eje) in _SEGMENTOS.items():
            bordes[nombre], bordes[f'{nombre}_diagnostico'] = _medir_borde(
                scan, sectores, eje)
        bordes_ok = all(bordes[f'{nombre}_diagnostico']['valido']
                        for nombre in _SEGMENTOS)
        if bordes_ok:
            x_izq, x_der = bordes['borde_x_izquierdo'], bordes['borde_x_derecho']
            y_sur, y_norte = bordes['borde_y_sur'], bordes['borde_y_norte']
            ancho_x, ancho_y = x_der - x_izq, y_norte - y_sur
            centro_lidar_x = (x_der + x_izq) / 2.
            centro_lidar_y = (y_norte + y_sur) / 2.
            # Fase 4 define el origen del LiDAR 3.5 cm detrás de base_link.
            # Llevar el centro estimado del cruce al marco del robot requiere
            # sumar el extrínseco firmado (−0.035 m), exactamente una vez.
            centro_robot_x, centro_robot_y = centro_robot_desde_lidar(
                (centro_lidar_x, centro_lidar_y))
            ancho_ok = (ANCHO_MIN_M < ancho_x < ANCHO_MAX_M
                        and ANCHO_MIN_M < ancho_y < ANCHO_MAX_M)
            centrado = ancho_ok and centrado_en_robot(
                (centro_robot_x, centro_robot_y))
            bordes_diag = {
                'validos': True, 'ancho_x_m': ancho_x, 'ancho_y_m': ancho_y,
                'centro_lidar_xy_m': (centro_lidar_x, centro_lidar_y),
                'centro_robot_xy_m': (centro_robot_x, centro_robot_y),
                # Alias compatible para consumidores previos: explícitamente
                # sigue siendo la coordenada geométrica en marco LiDAR.
                'centro_local_xy_m': (centro_lidar_x, centro_lidar_y),
                'offset_lidar_x_m': OFFSET_LIDAR_X,
                'anchos_compatibles': ancho_ok, 'centrado': centrado,
            }
        else:
            centrado = False
            bordes_diag = {
                'validos': False, 'anchos_compatibles': False, 'centrado': False,
            }

        aperturas_laterales = all(
            aperturas[d]['apertura_confirmada'] for d in ('izquierda', 'derecha')
        )
        continuidad_frontal = aperturas['frente']['apertura_confirmada']
        valido = (all(aperturas[d]['apertura_confirmada'] for d in _EJES)
                  and frente_estado in (
                      'sin_retorno_dentro_del_alcance',
                      'apertura_frontal_con_retorno_finito')
                  and bordes_ok and centrado)
        return {
            'valido': valido,
            'motivo': ('cruce_cuatro_direcciones_desde_centro' if valido
                       else 'evidencia_geometrica_incompleta'),
            'aperturas': aperturas,
            'aperturas_laterales_confirmadas': aperturas_laterales,
            'continuidad_frontal': frente_estado,
            'continuidad_frontal_confirmada': continuidad_frontal,
            'frente_m': (frente if frente is not None and math.isfinite(frente)
                         else None),
            'frente_sin_retorno': (frente is not None and math.isinf(frente)),
            'bordes': bordes_diag,
            'estimaciones_borde': {nombre: bordes[nombre] for nombre in _SEGMENTOS},
        }
    except (AttributeError, TypeError, ValueError, OverflowError) as exc:
        return {'valido': False, 'motivo': 'entrada_invalida', 'detalle': str(exc)}


class ReconocedorN0EnSesion:
    """Exige cinco scans válidos, reposo, centrado y pose estable."""
    def __init__(self):
        self.racha = 0
        self.centros = deque(maxlen=MUESTRAS)
        self.ultimo = None

    def reiniciar(self):
        self.racha = 0
        self.centros.clear()
        self.ultimo = None

    def observar_scan(self, scan, *, reposo: bool, pose_estable: bool):
        d = evaluar_geometria_cruce_centro(scan)
        bordes_validos = d.get('bordes', {}).get('validos', False)
        centro = d.get('bordes', {}).get('centro_robot_xy_m')
        if bordes_validos and centro is not None:
            self.centros.append(centro)
        else:
            self.centros.clear()
        geometria_estable = (None if not bordes_validos else (
            len(self.centros) >= 1
            and max(p[0] for p in self.centros) - min(p[0] for p in self.centros)
            <= TOL_ESTABILIDAD_M
            and max(p[1] for p in self.centros) - min(p[1] for p in self.centros)
            <= TOL_ESTABILIDAD_M
        ))
        odometria_estable = pose_estable is True
        estabilidad_pose = (odometria_estable and geometria_estable is True)
        if not bordes_validos:
            estabilidad_motivo = 'no_evaluable_bordes_geometricos_rechazados'
        elif not d.get('bordes', {}).get('centrado', False):
            estabilidad_motivo = 'evaluable_independiente_del_rechazo_de_centrado'
        else:
            estabilidad_motivo = 'geometria_y_odom_evaluadas'
        condiciones = {
            'aperturas_laterales': d.get('aperturas_laterales_confirmadas', False),
            'bordes': d.get('bordes', {}).get('validos', False),
            'continuidad_frontal': d.get('continuidad_frontal_confirmada', False),
            'centrado': d.get('bordes', {}).get('centrado', False),
            'reposo': reposo is True,
            'estabilidad_geometrica': geometria_estable,
            'estabilidad_odom': odometria_estable,
            'estabilidad_pose': estabilidad_pose,
        }
        d['condiciones'] = condiciones
        d['estabilidad'] = {
            'geometrica': geometria_estable,
            'odometrica': odometria_estable,
            'conjunta': estabilidad_pose,
            'motivo': estabilidad_motivo,
        }
        self.racha = self.racha + 1 if all(condiciones.values()) else 0
        d['racha_cruce'] = self.racha
        self.ultimo = d
        return self.racha >= MUESTRAS, d
