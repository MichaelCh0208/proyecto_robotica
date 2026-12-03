#!/usr/bin/env python3
"""Ensayo aislado de velocidad longitudinal; pasivo por defecto.

El nodo no forma parte del ejecutor DFS. Solo ``--mover`` habilita el
publicador, y cada invocación ejecuta una sola condición experimental.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import math
from pathlib import Path
import sys
import time
import uuid

ANCHO_PASILLO_M = 0.80
V_MAXIMA_M_S = 0.060
MAX_DISTANCIA_M = 2.50
MAX_DURACION_S = 75.0
DURACION_FASE_S = 20.0
MAX_EDAD_SENSOR_S = 0.70  # Fase 1 y Fase 5.
MAX_ESPERA_INICIAL_S = 10.0  # Fase 1.
UMBRAL_PARADA_FRONTAL_M = 0.55  # Seguimiento DFS actual.
OFFSET_LIDAR_X_M = -0.035  # Fase 1.
V_REPOSO_M_S = 0.005  # Fase 5.
W_REPOSO_RAD_S = 0.020  # Fase 5.
TIEMPO_REPOSO_S = 0.80  # Fase 5.
MUESTRAS_REPOSO = 5
TOL_LATERAL_ESTABLE_M = 0.012  # Criterio rápido existente de Fase 5.
TOL_ANGULAR_ESTABLE_RAD = math.radians(2.0)  # Criterio rápido existente de Fase 5.
MAX_DESVIO_LATERAL_ODOM_M = 0.15  # Fase 5.
MAX_DERIVA_RUMBO_RAD = math.radians(8.0)  # Fase 5.
MAX_DERIVA_POSE_REPOSO_M = 0.01  # Criterio de estabilidad usado en N0.
TIEMPO_MAX_CONFIRMACION_PARADA_S = 5.0

PERFILES = {
    'diagnostico': (),
    'velocidad_003': (0.030,),
    'velocidad_006': (0.060,),
    'reduccion_006_0015': (0.060, 0.015),
    'reduccion_0015_cero': (0.015,),
    'parada_006': (0.060,),
}

CSV_CAMPOS = (
    'id_prueba', 'perfil', 'reloj_monotonico_s', 'tiempo_monotonico_desde_inicio_s',
    'tiempo_simulacion_s', 'stamp_scan_s', 'recepcion_scan_monotonica_s',
    'stamp_odom_s', 'recepcion_odom_monotonica_s', 'publicacion_comando_monotonica_s',
    'secuencia_scan', 'secuencia_odom', 'velocidad_solicitada_m_s',
    'duplicados_scan', 'duplicados_odom',
    'velocidad_lineal_medida_m_s', 'velocidad_angular_medida_rad_s',
    'posicion_longitudinal_m', 'posicion_transversal_m', 'yaw_rad',
    'desviacion_yaw_desde_inicio_rad',
    'distancia_frontal_m', 'limite_inferior_frontal_m', 'tipo_evidencia_frontal',
    'estado', 'motivo',
)


@dataclass(frozen=True)
class GeometriaPasillo:
    error_lateral_m: float
    error_angular_rad: float
    ancho_m: float
    pared_izquierda: tuple
    pared_derecha: tuple


def _funciones_geometria_fase2():
    raiz = Path(__file__).resolve().parents[4]
    soporte = raiz / 'navegacion_autonoma' / 'control' / 'soporte_integracion'
    if str(soporte) not in sys.path:
        sys.path.insert(0, str(soporte))
    from recuperacion_pasillo_l_v2 import (  # importación diferida: sin ROS en pruebas offline
        recta_pared_derecha, recta_pared_izquierda, paredes_compatibles,
    )
    return recta_pared_derecha, recta_pared_izquierda, paredes_compatibles


def validar_scan(scan):
    """Verifica estructura/rangos; +inf se conserva como retorno ausente válido."""
    if (scan is None or len(scan.ranges) < 180
            or not math.isfinite(float(scan.angle_min))
            or not math.isfinite(float(scan.angle_increment))
            or scan.angle_increment <= 0
            or not math.isfinite(float(scan.range_min))
            or not math.isfinite(float(scan.range_max))
            or scan.range_min <= 0 or scan.range_max <= scan.range_min):
        return False, 'estructura_lidar_invalida'
    for raw in scan.ranges:
        r = float(raw)
        if math.isnan(r) or r == -math.inf:
            return False, 'rango_lidar_nan_o_negativo'
        if math.isfinite(r) and not scan.range_min <= r <= scan.range_max:
            return False, 'rango_lidar_fuera_de_limites'
    return True, ''


def distancia_frontal(scan):
    """Retorna distancia medida o límite de alcance explícito, nunca inventado."""
    valid, reason = validar_scan(scan)
    if not valid:
        return None, None, 'medicion_invalida:' + reason
    frente = []
    frente_n = 0
    for idx, raw in enumerate(scan.ranges):
        angle = math.degrees(scan.angle_min + idx * scan.angle_increment) % 360.0
        if angle <= 5.0 or angle >= 355.0:
            frente_n += 1
            if math.isfinite(float(raw)):
                frente.append(float(raw))
    if frente:
        return min(frente), None, 'retorno_finito'
    if frente_n < 3:
        return None, None, 'medicion_invalida:sector_frontal_incompleto'
    # Las muestras +inf se aceptan como ausencia de eco hasta range_max.
    return None, float(scan.range_max), 'sin_retorno_dentro_del_alcance'


def geometria_pasillo(scan):
    """Reutiliza los ajustes robustos de pared de Fase 2/Fase 5."""
    valid, reason = validar_scan(scan)
    if not valid:
        return None, reason
    right_fn, left_fn, compatible_fn = _funciones_geometria_fase2()
    right = right_fn(scan)
    left = left_fn(scan)
    if right is None or left is None:
        return None, 'pared_lateral_no_ajustable'
    if not compatible_fn(right, left, ANCHO_PASILLO_M):
        return None, 'paredes_no_paralelas_o_ancho_incompatible'
    error_y = (left[0] - right[0]) / 2.0
    # Las dos estimaciones son de la misma recta longitudinal; usar su media
    # evita favorecer un solo lado cuando ambas superan el validador existente.
    error_theta = (left[1] + right[1]) / 2.0
    return GeometriaPasillo(error_y, error_theta, left[0] + right[0], left, right), ''


def _yaw(odom):
    q = odom.pose.pose.orientation
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _stamp_s(message):
    stamp = message.header.stamp
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def autoridad_unica(publicadores, nombre_nodo, suscriptores):
    """Autoridad exclusiva y puente conectado para el canal de movimiento."""
    return (len(publicadores) == 1 and publicadores[0] == nombre_nodo
            and int(suscriptores) >= 1)


class ControlEnsayoVelocidad:
    """FSM pura de ensayo, sin dependencia de ROS ni publicación propia."""

    def __init__(self, *, perfil='diagnostico', mover=False, max_distancia_m=2.0,
                 max_duracion_s=MAX_DURACION_S, duracion_fase_s=DURACION_FASE_S,
                 prueba_id=None, creado_monotonico_s=0.0):
        if perfil not in PERFILES:
            raise ValueError('perfil experimental desconocido')
        if mover and perfil == 'diagnostico':
            raise ValueError('--mover requiere un perfil de movimiento explícito')
        if (not math.isfinite(max_distancia_m) or not 0.05 <= max_distancia_m <= MAX_DISTANCIA_M
                or not math.isfinite(max_duracion_s)
                or not 10.0 <= max_duracion_s <= MAX_DURACION_S
                or not math.isfinite(duracion_fase_s) or not 0.1 <= duracion_fase_s <= 30.0):
            raise ValueError('límites del ensayo fuera del rango permitido')
        self.perfil = perfil
        self.mover = bool(mover)
        self.max_distancia_m = float(max_distancia_m)
        self.max_duracion_s = float(max_duracion_s)
        self.duracion_fase_s = float(duracion_fase_s)
        self.id_prueba = prueba_id or uuid.uuid4().hex
        self.creado_s = float(creado_monotonico_s)
        self.estado = 'DIAGNOSTICO_PASIVO' if not mover else 'PREPARACION'
        self.motivo = 'sin_autorizacion_de_movimiento' if not mover else ''
        self.scan = self.odom = None
        self.scan_rx_s = self.odom_rx_s = None
        self.scan_stamp_s = self.odom_stamp_s = None
        self.scan_seq = self.odom_seq = 0
        self._odom_valid = False
        self._ultimo_scan_stamp = self._ultimo_odom_stamp = None
        self.duplicados_scan = self.duplicados_odom = 0
        self._reloj_sensor_invalido = False
        self._scan_procesado = -1
        self._odom_reposo_ultimo = -1
        self._racha_geometria = 0
        self._geometria = None
        self._frontal_m = None
        self._frontal_limite_m = None
        self._frontal_tipo = 'sin_dato'
        self.inicio_activo_s = None
        self.inicio_xy = self.inicio_yaw = None
        self.stop_inicio_s = None
        self.stop_odom_seq = -1
        self.stop_xy = None
        self.stop_reposo_count = 0
        self.stop_confirmada = False
        self.comando_solicitado = 0.0
        self.command_publish_mono_s = None
        self._fase_actual = -1
        self._ultima_geometria_ok = False

    def recibir_scan(self, scan, recibido_monotonico_s, stamp_s=None):
        if stamp_s is not None and self._ultimo_scan_stamp is not None:
            if stamp_s == self._ultimo_scan_stamp:
                self.duplicados_scan += 1
                return
            if stamp_s < self._ultimo_scan_stamp:
                self._racha_geometria = 0
                self._geometria = None
                self._reloj_sensor_invalido = True
                return
        if stamp_s is not None:
            self._ultimo_scan_stamp = float(stamp_s)
        self.scan, self.scan_rx_s = scan, float(recibido_monotonico_s)
        self.scan_stamp_s = stamp_s
        self.scan_seq += 1
        ok, reason = validar_scan(scan)
        if not ok:
            self._racha_geometria = 0
            self._geometria = None
            self._frontal_m = self._frontal_limite_m = None
            self._frontal_tipo = 'medicion_invalida:' + reason
            return
        self._frontal_m, self._frontal_limite_m, self._frontal_tipo = distancia_frontal(scan)
        self._geometria, _ = geometria_pasillo(scan)
        self._ultima_geometria_ok = self._geometria is not None
        odom_stationary_and_fresh = (
            self._odom_valid and self.odom_rx_s is not None
            and 0.0 <= self.scan_rx_s-self.odom_rx_s <= MAX_EDAD_SENSOR_S
            and self._reposo_odom())
        if self._geometria is None:
            self._racha_geometria = 0
        elif (abs(self._geometria.error_lateral_m) <= TOL_LATERAL_ESTABLE_M
              and abs(self._geometria.error_angular_rad) <= TOL_ANGULAR_ESTABLE_RAD
              and odom_stationary_and_fresh):
            self._racha_geometria += 1
        else:
            self._racha_geometria = 0

    def recibir_odom(self, odom, recibido_monotonico_s, stamp_s=None):
        if stamp_s is not None and self._ultimo_odom_stamp is not None:
            if stamp_s == self._ultimo_odom_stamp:
                self.duplicados_odom += 1
                return
            if stamp_s < self._ultimo_odom_stamp:
                self._odom_valid = False
                self._reloj_sensor_invalido = True
                return
        if stamp_s is not None:
            self._ultimo_odom_stamp = float(stamp_s)
        self.odom, self.odom_rx_s = odom, float(recibido_monotonico_s)
        self.odom_stamp_s = stamp_s
        self.odom_seq += 1
        try:
            p = odom.pose.pose.position
            tw = odom.twist.twist
            vals = (p.x, p.y, _yaw(odom), tw.linear.x, tw.angular.z)
            self._odom_valid = all(math.isfinite(float(value)) for value in vals)
        except (AttributeError, TypeError, ValueError, OverflowError):
            self._odom_valid = False

    def sensores_frescos(self, ahora_s):
        return (self.scan_rx_s is not None and self.odom_rx_s is not None
                and 0.0 <= ahora_s - self.scan_rx_s <= MAX_EDAD_SENSOR_S
                and 0.0 <= ahora_s - self.odom_rx_s <= MAX_EDAD_SENSOR_S
                and (self.scan_stamp_s is None or self.odom_stamp_s is None
                     or abs(self.scan_stamp_s - self.odom_stamp_s) <= MAX_EDAD_SENSOR_S))

    def odometria_fresca(self, ahora_s):
        return (self._odom_valid and self.odom_rx_s is not None
                and 0.0 <= ahora_s-self.odom_rx_s <= MAX_EDAD_SENSOR_S)

    def _reposo_odom(self):
        if self.odom is None:
            return False
        twist = self.odom.twist.twist
        return (math.isfinite(twist.linear.x) and math.isfinite(twist.angular.z)
                and abs(twist.linear.x) <= V_REPOSO_M_S
                and abs(twist.angular.z) <= W_REPOSO_RAD_S)

    def despeje_frontal_suficiente(self, avance_restante_m=0.0):
        if self._frontal_tipo == 'retorno_finito':
            clearance = self._frontal_m + OFFSET_LIDAR_X_M
        elif self._frontal_tipo == 'sin_retorno_dentro_del_alcance':
            clearance = self._frontal_limite_m + OFFSET_LIDAR_X_M
        else:
            return False
        return clearance >= avance_restante_m + UMBRAL_PARADA_FRONTAL_M

    def preflight_listo(self, ahora_s):
        return (self.mover and self.estado in ('PREPARACION', 'ESPERA_PUENTE')
                and self.sensores_frescos(ahora_s) and self._odom_valid
                and not self._reloj_sensor_invalido
                and self._racha_geometria >= 5 and self._reposo_odom()
                and self.despeje_frontal_suficiente(self.max_distancia_m))

    def iniciar(self, ahora_s):
        if not self.preflight_listo(ahora_s):
            raise RuntimeError('preflight_geometrico_odom_lidar_incompleto')
        if not self.sensores_frescos(ahora_s):
            raise RuntimeError('sensores_obsoletos_antes_de_iniciar')
        p = self.odom.pose.pose.position
        self.inicio_xy = (float(p.x), float(p.y))
        self.inicio_yaw = _yaw(self.odom)
        self.inicio_activo_s = float(ahora_s)
        self.estado = 'ENSAYO_ACTIVO'
        self.motivo = 'perfil_iniciado_con_preflight_valido'

    def _avance_y_deriva(self):
        p = self.odom.pose.pose.position
        dx, dy = float(p.x) - self.inicio_xy[0], float(p.y) - self.inicio_xy[1]
        cs, sn = math.cos(self.inicio_yaw), math.sin(self.inicio_yaw)
        return dx * cs + dy * sn, -dx * sn + dy * cs

    def solicitar_parada(self, motivo, ahora_s):
        if self.estado in ('PARADA_CONFIRMADA', 'FINALIZADO'):
            return
        if self.stop_inicio_s is None:
            self.stop_inicio_s = float(ahora_s)
            self.stop_odom_seq = self.odom_seq
            if self.odom is not None:
                p = self.odom.pose.pose.position
                self.stop_xy = (float(p.x), float(p.y))
            self.stop_reposo_count = 0
        self.comando_solicitado = 0.0
        self.estado = 'CONFIRMANDO_REPOSO'
        self.motivo = str(motivo)

    def _programar_velocidad(self, ahora_s):
        transcurrido = ahora_s - self.inicio_activo_s
        fases = PERFILES[self.perfil]
        if self.perfil == 'reduccion_006_0015':
            fase = 0 if transcurrido < self.duracion_fase_s else 1
            return fases[fase] if transcurrido < 2 * self.duracion_fase_s else 0.0, fase
        if self.perfil == 'reduccion_0015_cero':
            return (0.015 if transcurrido < self.duracion_fase_s else 0.0,
                    0 if transcurrido < self.duracion_fase_s else 1)
        if self.perfil == 'parada_006':
            return (0.060 if transcurrido < self.duracion_fase_s else 0.0,
                    0 if transcurrido < self.duracion_fase_s else 1)
        return (fases[0] if transcurrido < self.duracion_fase_s else 0.0,
                0 if transcurrido < self.duracion_fase_s else 1)

    def tick(self, ahora_s, *, autoridad_valida=True):
        ahora_s = float(ahora_s)
        if self.estado == 'DIAGNOSTICO_PASIVO':
            if ahora_s - self.creado_s >= self.max_duracion_s:
                self.estado = 'FINALIZADO'
                self.motivo = 'limite_tiempo_diagnostico_pasivo'
            return 0.0
        if self.estado == 'PREPARACION':
            if ahora_s - self.creado_s >= MAX_ESPERA_INICIAL_S:
                self.estado = 'FALLO_PRECHECK'
                self.motivo = 'plazo_de_preflight_excedido'
            return 0.0
        if self.estado == 'ESPERA_PUENTE':
            return 0.0
        if self.estado == 'ENSAYO_ACTIVO':
            if self._reloj_sensor_invalido:
                self.solicitar_parada('reloj_de_sensor_retrocedio', ahora_s)
                return 0.0
            if not autoridad_valida:
                self.solicitar_parada('autoridad_cmd_vel_perdida', ahora_s)
                return 0.0
            if not self.sensores_frescos(ahora_s):
                self.solicitar_parada('perdida_o_antiguedad_de_sensor', ahora_s)
                return 0.0
            if not self._odom_valid:
                self.solicitar_parada('odometria_invalida', ahora_s)
                return 0.0
            if not self._ultima_geometria_ok or self._geometria is None:
                self.solicitar_parada('perdida_de_paredes_laterales', ahora_s)
                return 0.0
            if (abs(self._geometria.error_lateral_m) > TOL_LATERAL_ESTABLE_M
                    or abs(self._geometria.error_angular_rad) > TOL_ANGULAR_ESTABLE_RAD):
                self.solicitar_parada('desviacion_lateral_o_angular_incompatible', ahora_s)
                return 0.0
            avance, deriva = self._avance_y_deriva()
            yaw = _yaw(self.odom)
            dyaw = (yaw - self.inicio_yaw + math.pi) % (2.0 * math.pi) - math.pi
            if avance < -0.03 or abs(deriva) > MAX_DESVIO_LATERAL_ODOM_M:
                self.solicitar_parada('desviacion_odom_lateral_o_retroceso', ahora_s)
                return 0.0
            if abs(dyaw) > MAX_DERIVA_RUMBO_RAD:
                self.solicitar_parada('deriva_angular_odom', ahora_s)
                return 0.0
            restante = max(0.0, self.max_distancia_m - avance)
            if not self.despeje_frontal_suficiente(restante):
                self.solicitar_parada('distancia_frontal_insuficiente_para_cota', ahora_s)
                return 0.0
            if ahora_s - self.inicio_activo_s >= (
                    self.max_duracion_s-TIEMPO_MAX_CONFIRMACION_PARADA_S):
                self.solicitar_parada('limite_tiempo_maximo', ahora_s)
                return 0.0
            if avance >= self.max_distancia_m:
                self.solicitar_parada('limite_distancia_maxima', ahora_s)
                return 0.0
            target, phase = self._programar_velocidad(ahora_s)
            self._fase_actual = phase
            if target == 0.0:
                self.solicitar_parada('perfil_completado', ahora_s)
                return 0.0
            self.comando_solicitado = target
            return target
        if self.estado in ('CONFIRMANDO_REPOSO', 'PARADA_NO_VERIFICABLE'):
            self.comando_solicitado = 0.0
            if self._odom_valid and self.odom_seq > self.stop_odom_seq:
                if self.odom_seq != self._odom_reposo_ultimo:
                    self._odom_reposo_ultimo = self.odom_seq
                    stationary = self._reposo_odom()
                    if self.stop_xy is not None:
                        p = self.odom.pose.pose.position
                        stationary = stationary and math.hypot(
                            float(p.x) - self.stop_xy[0],
                            float(p.y) - self.stop_xy[1]) <= MAX_DERIVA_POSE_REPOSO_M
                    self.stop_reposo_count = self.stop_reposo_count + 1 if stationary else 0
                if (ahora_s - self.stop_inicio_s >= TIEMPO_REPOSO_S
                        and self.stop_reposo_count >= MUESTRAS_REPOSO
                        and self.odometria_fresca(ahora_s)):
                    self.estado = 'PARADA_CONFIRMADA'
                    self.stop_confirmada = True
                    self.motivo += '; reposo_confirmado_con_odom_posterior'
            if (self.stop_inicio_s is not None
                    and ahora_s - self.stop_inicio_s >= TIEMPO_MAX_CONFIRMACION_PARADA_S
                    and self.estado == 'CONFIRMANDO_REPOSO'):
                self.estado = 'PARADA_NO_VERIFICABLE'
                self.motivo += '; reposo_no_verificable_en_plazo'
            if (self.inicio_activo_s is not None
                    and ahora_s - self.inicio_activo_s >= self.max_duracion_s
                    and not self.stop_confirmada):
                self.estado = 'FINALIZADO'
                self.motivo += '; limite_total_de_ensayo'
            return 0.0
        return 0.0

    def registrar_publicacion(self, instante_monotonico_s):
        self.command_publish_mono_s = float(instante_monotonico_s)

    def fila_csv(self, ahora_s):
        p = self.odom.pose.pose.position if self.odom is not None else None
        twist = self.odom.twist.twist if self.odom is not None else None
        longitudinal = transversal = yaw = None
        yaw_error = None
        if p is not None and self.inicio_xy is not None:
            dx, dy = float(p.x) - self.inicio_xy[0], float(p.y) - self.inicio_xy[1]
            cs, sn = math.cos(self.inicio_yaw), math.sin(self.inicio_yaw)
            longitudinal, transversal = dx * cs + dy * sn, -dx * sn + dy * cs
            yaw = _yaw(self.odom)
            yaw_error = (yaw-self.inicio_yaw+math.pi) % (2.0*math.pi)-math.pi
        elif p is not None:
            longitudinal, transversal, yaw = float(p.x), float(p.y), _yaw(self.odom)
        return {
            'id_prueba': self.id_prueba, 'perfil': self.perfil,
            'reloj_monotonico_s': ahora_s,
            'tiempo_monotonico_desde_inicio_s': (ahora_s-self.inicio_activo_s
                                                  if self.inicio_activo_s is not None else ''),
            'tiempo_simulacion_s': self.odom_stamp_s if self.odom_stamp_s is not None else '',
            'stamp_scan_s': self.scan_stamp_s if self.scan_stamp_s is not None else '',
            'recepcion_scan_monotonica_s': self.scan_rx_s if self.scan_rx_s is not None else '',
            'stamp_odom_s': self.odom_stamp_s if self.odom_stamp_s is not None else '',
            'recepcion_odom_monotonica_s': self.odom_rx_s if self.odom_rx_s is not None else '',
            'publicacion_comando_monotonica_s': (self.command_publish_mono_s
                                                  if self.command_publish_mono_s is not None else ''),
            'secuencia_scan': self.scan_seq, 'secuencia_odom': self.odom_seq,
            'duplicados_scan': self.duplicados_scan,
            'duplicados_odom': self.duplicados_odom,
            'velocidad_solicitada_m_s': self.comando_solicitado,
            'velocidad_lineal_medida_m_s': twist.linear.x if twist else '',
            'velocidad_angular_medida_rad_s': twist.angular.z if twist else '',
            'posicion_longitudinal_m': longitudinal if longitudinal is not None else '',
            'posicion_transversal_m': transversal if transversal is not None else '',
            'yaw_rad': yaw if yaw is not None else '',
            'desviacion_yaw_desde_inicio_rad': yaw_error if yaw_error is not None else '',
            'distancia_frontal_m': self._frontal_m if self._frontal_m is not None else '',
            'limite_inferior_frontal_m': self._frontal_limite_m if self._frontal_limite_m is not None else '',
            'tipo_evidencia_frontal': self._frontal_tipo,
            'estado': self.estado, 'motivo': self.motivo,
        }


class RegistroCSV:
    def __init__(self, path):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.stream = self.path.open('x', newline='', encoding='utf-8')
        self.writer = csv.DictWriter(self.stream, fieldnames=CSV_CAMPOS)
        self.writer.writeheader()

    def escribir(self, row):
        self.writer.writerow(row)
        self.stream.flush()

    def cerrar(self):
        self.stream.close()

    def __enter__(self):
        return self

    def __exit__(self, *_exc):
        self.cerrar()


def _crear_nodo(args):
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    class NodoEnsayoVelocidad(Node):
        def __init__(self):
            super().__init__('ensayo_velocidad_lineal_pasillo')
            self.engine = ControlEnsayoVelocidad(
                perfil=args.perfil, mover=args.mover,
                max_distancia_m=args.distancia_max,
                max_duracion_s=args.duracion_max,
                duracion_fase_s=args.duracion_fase,
                prueba_id=args.id_prueba, creado_monotonico_s=time.monotonic())
            self.publisher = None
            self._inicio_espera_puente = None
            self._scan_seq = self._odom_seq = 0
            self._ultimo_tick_s = time.monotonic()
            self._csv = RegistroCSV(args.csv)
            self.create_subscription(LaserScan, '/scan', self._scan_cb,
                                     qos_profile_sensor_data)
            self.create_subscription(Odometry, '/odom', self._odom_cb,
                                     qos_profile_sensor_data)
            self._timer = self.create_timer(.05, self._timer_cb)
            self.get_logger().info(
                'Ensayo de velocidad pasivo' if not args.mover else
                f'Ensayo activo explícito: perfil={args.perfil}; v angular=0')

        def _scan_cb(self, msg):
            now = time.monotonic()
            try:
                self.engine.recibir_scan(msg, now, _stamp_s(msg))
            except Exception as exc:
                self._fallar_callback(exc, now)

        def _odom_cb(self, msg):
            now = time.monotonic()
            try:
                self.engine.recibir_odom(msg, now, _stamp_s(msg))
            except Exception as exc:
                self._fallar_callback(exc, now)

        def _publicadores_cmd(self):
            return self.get_publishers_info_by_topic('/cmd_vel')

        def _autoridad_valida(self):
            if self.publisher is None:
                return False
            publishers = self._publicadores_cmd()
            return autoridad_unica(
                [publisher.node_name for publisher in publishers], self.get_name(),
                self.publisher.get_subscription_count())

        def _publicar(self, v):
            if self.publisher is None:
                return
            from geometry_msgs.msg import Twist
            msg = Twist()
            msg.linear.x = float(v)
            msg.angular.z = 0.0
            self.publisher.publish(msg)
            now = time.monotonic()
            self.engine.registrar_publicacion(now)
            return now

        def _fallar_callback(self, exc, now):
            self.engine.solicitar_parada(
                f'excepcion:{type(exc).__name__}:{exc}', now)
            if self.publisher is not None:
                try:
                    self._publicar(0.0)
                except Exception as stop_exc:
                    self.get_logger().error(
                        f'No se pudo solicitar cero: {type(stop_exc).__name__}:{stop_exc}')
            self.get_logger().error(self.engine.motivo)

        def _timer_cb(self):
            now = time.monotonic()
            try:
                if (self.engine.estado == 'PREPARACION'
                        and self.engine.preflight_listo(now)):
                    # Antes de crear el publicador no debe existir otra autoridad.
                    if self._publicadores_cmd():
                        self.engine.estado = 'FALLO_PRECHECK'
                        self.engine.motivo = 'publicador_cmd_vel_preexistente'
                    else:
                        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
                        self.engine.estado = 'ESPERA_PUENTE'
                        self._inicio_espera_puente = now
                if self.engine.estado == 'ESPERA_PUENTE':
                    if (self._autoridad_valida()
                            and self.engine.preflight_listo(now)):
                        self.engine.iniciar(now)
                    elif now - self._inicio_espera_puente >= 3.0:
                        self.engine.estado = 'FALLO_PRECHECK'
                        self.engine.motivo = 'puente_cmd_vel_no_disponible_o_no_exclusivo'
                authority = self._autoridad_valida() if self.publisher is not None else True
                target = self.engine.tick(now, autoridad_valida=authority)
                if self.publisher is not None:
                    self._publicar(target)
                self._csv.escribir(self.engine.fila_csv(now))
                self._ultimo_tick_s = now
            except Exception as exc:
                self._fallar_callback(exc, now)
                try:
                    self._csv.escribir(self.engine.fila_csv(now))
                except Exception as csv_exc:
                    self.get_logger().error(
                        f'Error de registro CSV: {type(csv_exc).__name__}:{csv_exc}')

        def cerrar(self):
            try:
                if self.publisher is not None:
                    for _ in range(12):
                        try:
                            self._publicar(0.0)
                            if rclpy.ok():
                                rclpy.spin_once(self, timeout_sec=.05)
                        except Exception as exc:
                            self.get_logger().error(
                                f'Fallo al mantener cero durante cierre: '
                                f'{type(exc).__name__}:{exc}')
                            break
            finally:
                self._csv.cerrar()

    return NodoEnsayoVelocidad


def construir_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mover', action='store_true',
                        help='Autoriza explícitamente el ensayo con movimiento')
    parser.add_argument('--perfil', choices=tuple(PERFILES), default='diagnostico')
    parser.add_argument('--distancia-max', type=float, default=2.0,
                        help='Límite de recorrido neto (máximo 2.50 m)')
    parser.add_argument('--duracion-max', type=float, default=MAX_DURACION_S,
                        help='Límite total (10 a 75 s; incluye hasta 5 s de confirmación)')
    parser.add_argument('--duracion-fase', type=float, default=DURACION_FASE_S,
                        help='Segundos por consigna antes de reducir o parar (máximo 30)')
    parser.add_argument('--id-prueba', default=None)
    parser.add_argument('--csv', default=None)
    return parser


def main(argv=None):
    parser = construir_parser()
    args = parser.parse_args(argv)
    if args.distancia_max > MAX_DISTANCIA_M or args.duracion_max > MAX_DURACION_S:
        parser.error('se exceden los límites máximos del ensayo')
    if args.mover and args.perfil == 'diagnostico':
        parser.error('--mover requiere un --perfil de movimiento')
    prueba_id = args.id_prueba or uuid.uuid4().hex
    args.id_prueba = prueba_id
    if args.csv is None:
        stamp = time.strftime('%Y%m%d_%H%M%S', time.gmtime())
        args.csv = str(Path(__file__).resolve().parents[1] / 'resultados' /
                       f'velocidad_{args.perfil}_{stamp}_{prueba_id[:8]}.csv')
    import rclpy
    rclpy.init(args=None)
    node = _crear_nodo(args)()
    node.args = args
    try:
        while rclpy.ok() and node.engine.estado not in (
                'PARADA_CONFIRMADA', 'FALLO_PRECHECK', 'FINALIZADO'):
            rclpy.spin_once(node, timeout_sec=.05)
    except KeyboardInterrupt:
        node.engine.solicitar_parada('interrupcion_manual', time.monotonic())
        node.get_logger().warning('Interrupción manual; enviando solicitud de cero')
    except Exception as exc:
        node._fallar_callback(exc, time.monotonic())
    finally:
        try:
            node.cerrar()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    print(f'prueba={prueba_id} estado={node.engine.estado} motivo={node.engine.motivo}')
    print(f'csv={args.csv}; parada_confirmada={node.engine.stop_confirmada}')
    return 0 if node.engine.estado == 'PARADA_CONFIRMADA' or not args.mover else 2


if __name__ == '__main__':
    raise SystemExit(main())
