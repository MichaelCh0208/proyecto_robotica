#!/usr/bin/env python3
"""Coordinador ROS DFS: modo pasivo predeterminado, una transición activa máxima.

Este módulo no inicia ROS al importarse. El nodo central es dueño exclusivo de
/cmd_vel; el adaptador de seguimiento solo entrega intenciones de velocidad.
"""
from __future__ import annotations

import argparse
from collections import deque
import json
import math
import sys
import time
import uuid
from dataclasses import dataclass
from pathlib import Path

try:
    from .eventos_maniobra import EventoManiobra, validar_evento_ros
    from .preflight_ros import diagnosticar, odom_valida, scan_valido
    from .reconocimiento_cruce_centro import ReconocedorN0EnSesion
    from .seguimiento_pasillo_core import (
        MAX_AVANCE, MAX_EDAD, MAX_TIEMPO, MUESTRAS,
        UMBRAL_REPOSO_V, UMBRAL_REPOSO_W,
    )
except ImportError:
    from eventos_maniobra import EventoManiobra, validar_evento_ros
    from preflight_ros import diagnosticar, odom_valida, scan_valido
    from reconocimiento_cruce_centro import ReconocedorN0EnSesion
    from seguimiento_pasillo_core import (
        MAX_AVANCE, MAX_EDAD, MAX_TIEMPO, MUESTRAS,
        UMBRAL_REPOSO_V, UMBRAL_REPOSO_W,
    )


def debe_crear_publicador(mover: bool) -> bool:
    """Solo el modo activo explícito crea la autoridad de velocidades."""
    return mover is True


def autoridad_unica(nombres_publicadores: tuple[str, ...], nombre_propio: str,
                    suscriptores: int) -> bool:
    return (nombres_publicadores == (nombre_propio,) and suscriptores >= 1)


def referencia_n0_congelada(root_ready: bool) -> bool:
    return root_ready is True


def limite_temporal_activo_vencido(inicio_s, ahora_s: float, limite_s: float) -> bool:
    if (inicio_s is None or any(isinstance(t, bool) or not isinstance(t, (int, float))
                                or not math.isfinite(t)
                                for t in (inicio_s, ahora_s, limite_s))
            or limite_s <= 0):
        return True
    if ahora_s < inicio_s:
        return True
    return ahora_s - inicio_s >= limite_s


def limite_temporal_aplica(modo: str) -> bool:
    return modo in {'activo_preflight', 'activo_espera_puente',
                    'activo_transicion_unica', 'activo_ida_vuelta'}


TIEMPO_MAX_CONFIRMACION_PARADA_S = 2.0


def parada_no_verificable_vencida(inicio_s, ahora_s: float,
                                  limite_s: float = TIEMPO_MAX_CONFIRMACION_PARADA_S) -> bool:
    """El plazo solo clasifica falta de evidencia; nunca confirma reposo."""
    if (inicio_s is None or any(isinstance(t, bool) or not isinstance(t, (int, float))
                                or not math.isfinite(t)
                                for t in (inicio_s, ahora_s, limite_s))
            or limite_s <= 0 or ahora_s < inicio_s):
        return True
    return ahora_s - inicio_s >= limite_s


def estado_confirmacion_parada(confirmada: bool, inicio_s, ahora_s: float) -> str:
    if confirmada is True:
        return 'confirmada'
    if parada_no_verificable_vencida(inicio_s, ahora_s):
        return 'no_verificable'
    return 'pendiente'


class ConfirmadorParada:
    """No confunde enviar Twist cero con observar reposo físico posterior."""
    def __init__(self):
        self.secuencia_inicio = -1
        self.racha = 0
        self.confirmada = False

    def iniciar(self, secuencia_odom: int):
        self.secuencia_inicio = secuencia_odom
        self.racha = 0
        self.confirmada = False

    def observar(self, secuencia_odom: int, velocidad_lineal: float,
                 velocidad_angular: float, recibido_s: float, ahora_s: float):
        if secuencia_odom <= self.secuencia_inicio:
            return self.confirmada
        self.secuencia_inicio = secuencia_odom
        fresco = (math.isfinite(recibido_s) and math.isfinite(ahora_s)
                  and 0 <= ahora_s - recibido_s <= MAX_EDAD)
        quieto = (fresco and math.isfinite(velocidad_lineal)
                  and math.isfinite(velocidad_angular)
                  and abs(velocidad_lineal) <= UMBRAL_REPOSO_V
                  and abs(velocidad_angular) <= UMBRAL_REPOSO_W)
        self.racha = self.racha + 1 if quieto else 0
        self.confirmada = self.racha >= MUESTRAS
        return self.confirmada


@dataclass(frozen=True)
class MuestraOdom:
    pose: object
    frame_id: str


def _crear_nodo(args):
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        from nav_msgs.msg import Odometry
        from geometry_msgs.msg import TwistStamped
        from std_msgs.msg import String
    except ImportError as exc:
        raise RuntimeError('ROS 2 Jazzy no disponible; ejecutar source /opt/ros/jazzy/setup.bash') from exc

    # El detector y el estimador existentes son los únicos usados para
    # reconocer el cruce inicial y seguir el ramal.
    control = Path(__file__).resolve().parents[1] / 'control'
    if str(control) not in sys.path:
        sys.path.insert(0, str(control))
    try:
        from .adaptador_ros_seguimiento_dfs import AdaptadorROSSeguimientoFrontal
        from .adaptador_ros_retorno_dfs import (
            AdaptadorROSRetornoDFS, salida_robot_a_topologia,
            salidas_robot_a_topologia,
        )
        from .adaptadores_maniobra import DatosLlegada, EventoAdaptador, TipoEventoAdaptador
        from .confirmacion_geometrica import ObservacionCruce
        from .contrato_maniobras_dfs import EvidenciaPreparacion, rumbos_desde_salidas_relativas
        from .ejecutor_dfs import EjecutorDFS, EstadoEjecutor
        from .orquestador_dfs import OrquestadorDFS
        from .reconocimiento_espacial import Centro
        from .validacion_llegada_ros import PoseReposo, extraer_pose_odom
        from .validador_callejon_terminal import (
            EvidenciaCallejon, FuenteEvidencia, MuestraTerminal,
            validar_callejon_terminal,
        )
        from .estimador_paredes_n0_dfs import estimar_errores_paredes_detalle
    except ImportError:
        from adaptador_ros_seguimiento_dfs import AdaptadorROSSeguimientoFrontal
        from adaptador_ros_retorno_dfs import (
            AdaptadorROSRetornoDFS, salida_robot_a_topologia,
            salidas_robot_a_topologia,
        )
        from adaptadores_maniobra import DatosLlegada, EventoAdaptador, TipoEventoAdaptador
        from confirmacion_geometrica import ObservacionCruce
        from contrato_maniobras_dfs import EvidenciaPreparacion, rumbos_desde_salidas_relativas
        from ejecutor_dfs import EjecutorDFS, EstadoEjecutor
        from orquestador_dfs import OrquestadorDFS
        from reconocimiento_espacial import Centro
        from validacion_llegada_ros import PoseReposo, extraer_pose_odom
        from validador_callejon_terminal import (
            EvidenciaCallejon, FuenteEvidencia, MuestraTerminal,
            validar_callejon_terminal,
        )
        from estimador_paredes_n0_dfs import estimar_errores_paredes_detalle

    class NodoEjecutorDFS(Node):
        def _registrar_log_adaptador(self, nivel, mensaje):
            logger = self.get_logger()
            if nivel == 'info':
                logger.info(mensaje)
            elif nivel == 'warning':
                logger.warning(mensaje)
            elif nivel == 'error':
                logger.error(mensaje)
            elif nivel == 'debug':
                logger.debug(mensaje)
            else:
                raise ValueError(f'Nivel de registro no admitido: {nivel}')

        def __init__(self):
            super().__init__('ejecutor_autonomo_dfs')
            self.session_id = uuid.uuid4().hex
            self.scan = self.odom = None
            self.tscan = self.todom = None
            self.scan_ok = self.odom_ok = False
            self.scan_frame = self.odom_frame = None
            self._initial_scan_frame = self._initial_odom_frame = None
            self.scan_seq = self.odom_seq = 0
            self.pose = None
            self.last_scan_processed = 0
            self.scan_history = deque(maxlen=20)
            self.odom_history = deque(maxlen=200)
            self.root_odom = deque(maxlen=MUESTRAS)
            self.root_recognizer = ReconocedorN0EnSesion()
            self.root_ready = False
            self.root_front_m = None
            self.root_front_sin_retorno = False
            self.root_center = None
            self.root_yaw = None
            self.root_width_m = None
            self.root_geometry = None
            self.mode = 'pasivo' if not args.mover else 'activo_preflight'
            self.started_at = time.monotonic()
            self.active_started_s = self.started_at if args.mover else None
            self.publisher = None
            self.event_pub = self.create_publisher(String, '/dfs/maniobra_estado', 10)
            self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
            self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
            self.timer = self.create_timer(.05, self.on_timer)
            self.orq = self.ejecutor_dfs = self.adapter = self.order = None
            self.last_event_s = float('-inf')
            self.last_controller_state = None
            self.stopper = ConfirmadorParada()
            self.stop_requested = False
            self.stop_reason = ''
            self.stop_confirmed = False
            self.stop_requested_s = None
            self.terminal_result = None
            self.report = None
            self.prepared_passive = False
            self.preflight_started_s = None
            self.transition_finished = False
            self.current_leg = 'outbound'
            self.arrivals_confirmed = 0
            self.n1_id = None
            self._published_command_sequence = -1

        def on_scan(self, msg):
            now = time.monotonic()
            self.scan, self.tscan = msg, now
            self.scan_seq += 1
            self.scan_frame = msg.header.frame_id
            self.scan_ok = scan_valido(msg.ranges, msg.range_min, msg.range_max,
                                       msg.angle_increment)
            self.scan_history.append((self.session_id, msg, now))
            if self.adapter is not None:
                self.adapter.recibir_scan(msg, now)

        def on_odom(self, msg):
            now = time.monotonic()
            self.odom, self.todom = msg, now
            self.odom_seq += 1
            self.odom_frame = msg.header.frame_id
            q = msg.pose.pose.orientation
            tw = msg.twist.twist
            self.odom_ok = odom_valida(
                msg.pose.pose.position.x, msg.pose.pose.position.y,
                (q.x, q.y, q.z, q.w), tw.linear.x, tw.angular.z)
            try:
                self.pose = extraer_pose_odom(msg, now)
            except (ValueError, TypeError, AttributeError, OverflowError):
                self.odom_ok = False
                self.pose = None
            if self.odom_ok and self.pose is not None:
                self.odom_history.append(MuestraOdom(self.pose, msg.header.frame_id))
                self.root_odom.append(self.pose)
            if self.adapter is not None:
                self.adapter.recibir_odom(msg, now)
            if self.stop_requested and self.odom_ok and self.pose is not None:
                self.stop_confirmed = self.stopper.observar(
                    self.odom_seq, self.pose.v, self.pose.omega,
                    self.pose.recibido_s, now)

        def recent(self, now):
            return (self.scan is not None and self.odom is not None
                    and self.scan_ok and self.odom_ok
                    and self.tscan is not None and self.todom is not None
                    and 0 <= now-self.tscan <= MAX_EDAD
                    and 0 <= now-self.todom <= MAX_EDAD
                    and bool(self.scan_frame) and bool(self.odom_frame))

        def _frames_compatibles(self):
            return (self.scan_frame is not None and self.odom_frame is not None
                    and self.odom_frame == self._initial_odom_frame
                    and self.scan_frame == self._initial_scan_frame)

        def _detectar_n0(self):
            # N0 y su referencia geométrica pertenecen a la pose de entrada.
            # No se vuelven a estimar mientras el robot recorre el ramal.
            if referencia_n0_congelada(self.root_ready):
                return
            if self.scan_seq == self.last_scan_processed:
                return
            self.last_scan_processed = self.scan_seq
            if not self.recent(time.monotonic()):
                self.root_recognizer.reiniciar()
                self.get_logger().info('N0 actual: ' + json.dumps({
                    'racha': 0,
                    'scan_valido': self.scan_ok,
                    'odom_valida': self.odom_ok,
                    'motivo': ('medicion_lidar_invalida' if not self.scan_ok else
                               'sensores_ausentes_o_fuera_de_vigencia'),
                }, ensure_ascii=False, sort_keys=True))
                return
            if self._initial_scan_frame is None:
                self._initial_scan_frame = self.scan_frame
                self._initial_odom_frame = self.odom_frame
            if not self._frames_compatibles():
                self.root_recognizer.reiniciar()
                return
            v_ok = abs(self.pose.v) <= UMBRAL_REPOSO_V
            w_ok = abs(self.pose.omega) <= UMBRAL_REPOSO_W
            stable = (len(self.root_odom) >= MUESTRAS and
                      max(math.hypot(p.x-self.root_odom[-1].x,
                                     p.y-self.root_odom[-1].y)
                          for p in self.root_odom) <= .01 and
                      max(abs(math.atan2(math.sin(p.yaw-self.root_odom[-1].yaw),
                                         math.cos(p.yaw-self.root_odom[-1].yaw)))
                          for p in self.root_odom) <= math.radians(8.0))
            ready, diagnostico = self.root_recognizer.observar_scan(
                self.scan, reposo=v_ok and w_ok, pose_estable=stable)
            self.get_logger().info(
                'N0 actual: ' + json.dumps({
                    'racha': self.root_recognizer.racha,
                    'condiciones': diagnostico.get('condiciones'),
                    'aperturas': diagnostico.get('aperturas'),
                    'bordes': diagnostico.get('bordes'),
                    'estimaciones_borde': diagnostico.get('estimaciones_borde'),
                    'continuidad_frontal': diagnostico.get('continuidad_frontal'),
                    'estabilidad': diagnostico.get('estabilidad'),
                    'motivo': diagnostico.get('motivo'),
                }, ensure_ascii=False, sort_keys=True))
            if ready:
                self.root_ready = True
                self.root_front_m = diagnostico.get('frente_m')
                self.root_front_sin_retorno = diagnostico.get('frente_sin_retorno') is True
                # El evaluador ya transformó el centro del marco LiDAR a
                # base_link usando OFFSET_LIDAR_X. No reaplicar ese offset.
                centro_robot = diagnostico['bordes']['centro_robot_xy_m']
                self.root_width_m = diagnostico['bordes']['ancho_y_m']
                dx, dy = centro_robot
                c, s = math.cos(self.pose.yaw), math.sin(self.pose.yaw)
                self.root_center = Centro(self.pose.x + c*dx - s*dy,
                                          self.pose.y + s*dx + c*dy)
                self.root_yaw = self.pose.yaw
                self.root_geometry = ObservacionCruce(
                    self.pose.yaw, frente=True, izquierda=True,
                    atras=True, derecha=True)

        def _preflight(self, now):
            tipos = tuple(info.topic_type for info in self.get_publishers_info_by_topic('/cmd_vel'))
            return diagnosticar(
                tiempo_actual=now, ultimo_scan=self.tscan, ultimo_odom=self.todom,
                scan_correcto=self.scan_ok, odom_correcta=self.odom_ok,
                tipos_publicadores_cmd=tipos,
                max_edad_scan=MAX_EDAD, max_edad_odom=MAX_EDAD)

        def _autoridad_cmd_vel_ok(self):
            if self.publisher is None:
                return False
            endpoints = self.get_publishers_info_by_topic('/cmd_vel')
            nombres = tuple(sorted(x.node_name for x in endpoints))
            return (len(endpoints) == 1 and nombres == (self.get_name(),)
                    and self.publisher.get_subscription_count() >= 1)

        def _crear_publicador_y_preflight(self, now):
            if self.publisher is None:
                d = self._preflight(now)
                if not d.apto_preflight or d.publicadores_cmd_vel != 0:
                    self._terminar_sin_movimiento('preflight_rechazado: ' + '; '.join(d.observaciones))
                    return False
                self.publisher = self.create_publisher(TwistStamped, '/cmd_vel', 10)
                self.preflight_started_s = now
                self.mode = 'activo_espera_puente'
                return False
            if self._autoridad_cmd_vel_ok():
                return True
            if now - self.preflight_started_s > 3.0:
                self._terminar_sin_movimiento('preflight_rechazado: publicador único o puente no disponible')
            return False

        def _preparar_transicion(self, now):
            if not self.root_ready or not self.recent(now) or not self._frames_compatibles():
                self._terminar_sin_movimiento('N0 o sensores dejaron de ser válidos antes del despacho')
                return False
            exits = ('frente', 'izquierda', 'atras', 'derecha')
            if self.orq is None:
                self.orq = OrquestadorDFS()
                self.orq.registrar_raiz('N0', exits, self.root_center,
                                        self.root_geometry, tiempo_s=now)
            yaw_map = rumbos_desde_salidas_relativas(self.root_yaw, exits)
            self.adapter = AdaptadorROSSeguimientoFrontal(
                session_id=self.session_id,
                estimador=estimar_errores_paredes_detalle,
                autoridad_cmd_vel=lambda: not self._autoridad_cmd_vel_ok(),
                ancho_pasillo_m=self.root_width_m,
                log=self._registrar_log_adaptador)
            self.adapter.recibir_scan(self.scan, self.tscan)
            self.adapter.recibir_odom(self.odom, self.todom)
            self.ejecutor_dfs = EjecutorDFS(self.orq, self.adapter,
                                            exigir_sesion_eventos=True)
            self.resultado_propuesta = self.orq.proponer(tiempo_s=now,
                                                          limite_s=MAX_TIEMPO)
            evidencia = EvidenciaPreparacion(
                sesion_odom=self.session_id, nodo_actual='N0',
                salidas_disponibles=exits, rumbo_actual_rad=self.pose.yaw,
                rumbos_salidas_rad=yaw_map, instante_pose_s=self.pose.recibido_s,
                pose_vigente=True, scan_vigente=True, geometria_valida=True,
                robot_detenido=(abs(self.pose.v) <= UMBRAL_REPOSO_V
                                and abs(self.pose.omega) <= UMBRAL_REPOSO_W))
            preparado = self.ejecutor_dfs.preparar(self.resultado_propuesta,
                                                   evidencia, ahora_s=now)
            if not preparado.preparada:
                self._terminar_sin_movimiento('orden_rechazada: ' + preparado.motivo)
                return False
            self.order = preparado.orden
            if not args.mover:
                self.prepared_passive = True
                self.mode = 'pasivo_orden_preparada'
                self.get_logger().info('ORDEN DFS preparada en modo pasivo; no se publicarán velocidades ni se confirmará llegada')
                return True
            r = self.ejecutor_dfs.ejecutar(evidencia, ahora_s=now + 1e-6)
            if r.estado is not EstadoEjecutor.EJECUTANDO:
                self._terminar_sin_movimiento('despacho_rechazado: ' + r.detalle)
                return False
            self.mode = 'activo_transicion_unica'
            self.last_event_s = now
            self._publicar_evento('iniciada', 'SEGUIR_PASILLO', now,
                                  'Inicio de transición frontal autorizada')
            return True

        def _publicar_evento(self, evento, estado, instante, detalle=''):
            msg = String()
            msg.data = EventoManiobra(self.order.id_maniobra if self.order else 'sin-maniobra',
                evento, estado, instante, detalle, self.session_id).serializar()
            self.event_pub.publish(msg)

        def _publicar_twist(self, v=0.0, w=0.0):
            if self.publisher is None:
                return
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_footprint'
            msg.twist.linear.x = float(v)
            msg.twist.angular.z = float(w)
            self.publisher.publish(msg)

        def _terminal_evidence(self, now):
            if len(self.scan_history) < MUESTRAS or len(self.odom_history) < MUESTRAS:
                return None
            scans = list(self.scan_history)[-MUESTRAS:]
            odoms = list(self.odom_history)
            muestras = []
            usados = set()
            for session, scan, t_scan in scans:
                disponibles = [(abs(o.pose.recibido_s-t_scan), i, o)
                               for i, o in enumerate(odoms) if i not in usados]
                if not disponibles:
                    return None
                delta, i, odom = min(disponibles, key=lambda x: x[0])
                if delta > MAX_EDAD:
                    return None
                usados.add(i)
                muestras.append(MuestraTerminal(session, scan, t_scan, odom.pose))
            live = self.orq.supervisor.estado_actual()
            return EvidenciaCallejon(
                sesion_id=self.session_id, maniobra_id=self.order.id_maniobra,
                estado_seguimiento=self.adapter.core.estado,
                fuente=FuenteEvidencia.ROS_ACTUAL, instante_terminal_s=now,
                ahora_s=now, reserva_actual=live,
                inicio_reserva_s=self.order.reserva.inicio_monotonico_s,
                limite_reserva_s=self.order.reserva.limite_s,
                pose_inicio=PoseReposo(self.root_center.x, self.root_center.y,
                    self.root_yaw, 0.0, 0.0, self.todom),
                frente_inicio_m=self.root_front_m,
                frente_inicio_sin_retorno=self.root_front_sin_retorno,
                muestras=tuple(muestras))

        def _completar_transicion(self, now):
            if self.current_leg == 'return':
                self._completar_retorno(now)
                return
            evidencia = self._terminal_evidence(now)
            if evidencia is None:
                self._fallar_activo('evidencia_terminal_incompleta', now)
                return
            self.terminal_result = validar_callejon_terminal(
                evidencia, sesion_actual=self.session_id,
                maniobra_activa_id=self.order.id_maniobra)
            if not self.terminal_result.confirmable_dfs:
                self._fallar_activo('llegada_terminal_rechazada: '
                                    + self.terminal_result.motivo, now)
                return
            id_terminal = 'terminal-' + self.session_id[:12]
            llegada_scans = tuple(m.recibido_scan_s for m in evidencia.muestras)
            llegada_poses = tuple(m.pose for m in evidencia.muestras)
            geometria = ObservacionCruce(self.terminal_result.rumbo_rad,
                frente=False, izquierda=False, atras=True, derecha=False)
            llegada = DatosLlegada(
                id_nodo=id_terminal, salidas=('atras',), salida_regreso='atras',
                centro=Centro(*self.terminal_result.centro_xy), geometria=geometria,
                controlador_confirma_llegada=True, robot_detenido_confirmado=True,
                scans_s=llegada_scans, poses_reposo=llegada_poses,
                sesion_id=self.session_id, validacion_terminal=self.terminal_result)
            evento = self.adapter.evento_completado(llegada, now)
            r = self.ejecutor_dfs.procesar_eventos((evento,))
            self._publicar_evento('completada' if r.estado is EstadoEjecutor.CONFIRMADO else 'fallida',
                'PARADA_CENTRO', now, r.detalle)
            self._publicar_twist()
            self.transition_finished = True
            self.mode = 'completado' if r.estado is EstadoEjecutor.CONFIRMADO else 'fallo'
            if r.estado is EstadoEjecutor.CONFIRMADO:
                self.arrivals_confirmed += 1
                self.n1_id = id_terminal
                if args.mover and getattr(args, 'modo', 'una_transicion') == 'ida_vuelta':
                    self.transition_finished = False
                    self.mode = 'preparando_retorno'
                    self._preparar_retorno(now)
                    return
            self.report = {'resultado': self.mode, 'motivo': r.detalle,
                           'nodo_terminal': id_terminal if r.estado is EstadoEjecutor.CONFIRMADO else None,
                           'llegadas_confirmadas': self.arrivals_confirmed,
                           'sesion_id': self.session_id}

        def _preparar_retorno(self, now):
            """Reserva una segunda transacción viva desde N1 hacia el padre N0."""
            if (not self.recent(now) or not self._frames_compatibles()
                    or self.pose is None or abs(self.pose.v) > UMBRAL_REPOSO_V
                    or abs(self.pose.omega) > UMBRAL_REPOSO_W):
                self._fallo_preparacion_retorno(
                    'evidencia_actual_invalida_antes_de_preparar_retorno', now)
                return
            adapter = AdaptadorROSRetornoDFS(
                session_id=self.session_id, rumbo_n0_rad=self.root_yaw,
                centro_n0=self.root_center, ancho_pasillo_m=self.root_width_m)
            geometria_actual, motivo_geometria = adapter.validar_preparacion_actual(
                self.scan, self.odom, self.tscan, self.todom, now,
                ancho_pasillo_m=self.root_width_m)
            if not geometria_actual:
                self._fallo_preparacion_retorno(
                    'preparacion_retorno_rechazada:' + motivo_geometria, now)
                return
            resultado = self.orq.proponer(tiempo_s=now, limite_s=MAX_TIEMPO)
            propuesta = resultado.propuesta
            if (resultado.estado != 'en_curso' or propuesta is None
                    or propuesta.tipo != 'retroceder'
                    or propuesta.origen != self.n1_id
                    or propuesta.destino_esperado != 'N0'):
                self._fallo_preparacion_retorno('DFS_no_propuso_retroceso_N1_N0', now)
                return
            exits = ('atras',)
            yaw_map = rumbos_desde_salidas_relativas(self.pose.yaw, exits)
            adapter.recibir_scan(self.scan, self.tscan)
            adapter.recibir_odom(self.odom, self.todom)
            executor = EjecutorDFS(self.orq, adapter, exigir_sesion_eventos=True)
            evidencia = EvidenciaPreparacion(
                sesion_odom=self.session_id, nodo_actual='N1',
                salidas_disponibles=exits, rumbo_actual_rad=self.pose.yaw,
                rumbos_salidas_rad=yaw_map, instante_pose_s=self.pose.recibido_s,
                pose_vigente=True, scan_vigente=True,
                geometria_valida=geometria_actual,
                robot_detenido=True)
            preparado = executor.preparar(resultado, evidencia, ahora_s=now)
            if not preparado.preparada:
                self._fallo_preparacion_retorno(
                    'retorno_rechazado:' + preparado.motivo, now)
                return
            self.adapter = adapter
            self.ejecutor_dfs = executor
            self.order = preparado.orden
            self.current_leg = 'return'
            despacho = executor.ejecutar(evidencia, ahora_s=now+1e-6)
            if despacho.estado is not EstadoEjecutor.EJECUTANDO:
                self._fallo_preparacion_retorno(
                    'despacho_retorno_rechazado:' + despacho.detalle, now)
                return
            self.mode = 'activo_ida_vuelta'
            self.last_controller_state = adapter.core.estado
            self._publicar_evento('iniciada', adapter.core.estado, now,
                                  'Nueva reserva activa N1→N0; giro y retorno en la misma transacción')
            self.get_logger().info(
                f'Retorno DFS reservado: {self.order.id_maniobra}; N1→N0; '
                f'límite individual={MAX_TIEMPO:.0f}s; límite global='
                f'{getattr(args, "tiempo_max_global", 240.0):.0f}s')

        def _fallo_preparacion_retorno(self, motivo, now):
            """El N1 ya confirmado se conserva; no crea un movimiento nuevo."""
            self._publicar_twist(0.0, 0.0)
            self.mode = 'fallo_preparacion_retorno'
            self.transition_finished = True
            self.report = {
                'resultado': 'fallo', 'motivo': motivo,
                'causa_original_fallo': motivo,
                'llegadas_confirmadas': self.arrivals_confirmed,
                'nodo_actual_confirmado': 'N1',
                'nodos_dfs': tuple(self.orq.dfs.nodos),
                'pila_dfs': tuple(self.orq.dfs.pila),
                'segunda_transaccion_iniciada': False,
                'sesion_id': self.session_id,
            }
            self.get_logger().error(motivo)

        def _completar_retorno(self, now):
            adapter = self.adapter
            if not adapter.terminal:
                self._fallar_activo('N0_sin_racha_actual_de_reconocimiento_y_reposo', now)
                return
            d = adapter._reconocedor.ultimo or {}
            bordes = d.get('bordes', {})
            if (d.get('valido') is not True or bordes.get('validos') is not True
                    or d.get('aperturas_laterales_confirmadas') is not True
                    or d.get('continuidad_frontal_confirmada') is not True
                    or d.get('condiciones', {}).get('reposo') is not True
                    or d.get('condiciones', {}).get('estabilidad_pose') is not True):
                self._fallar_activo('evidencia_geometrica_N0_incompleta', now)
                return
            if len(adapter._pose_hist) < MUESTRAS:
                self._fallar_activo('odometria_post_centro_insuficiente', now)
                return
            center_local = bordes.get('centro_robot_xy_m')
            if center_local is None:
                self._fallar_activo('centro_geometrico_robot_N0_ausente', now)
                return
            dx, dy = center_local
            c, s = math.cos(self.pose.yaw), math.sin(self.pose.yaw)
            center = Centro(self.pose.x + c*dx-s*dy, self.pose.y+s*dx+c*dy)
            if center.distancia(self.root_center) > self.orq.reconocedor.radio_m:
                self._fallar_activo('centro_N0_no_coincide_con_padre_topologico', now)
                return
            available_robot = tuple(
                direction for direction in ('frente', 'izquierda', 'atras', 'derecha')
                if d.get('aperturas', {}).get(direction, {}).get('apertura_confirmada') is True)
            try:
                exits = salidas_robot_a_topologia(
                    available_robot, self.pose.yaw, self.root_yaw)
                regreso = salida_robot_a_topologia('atras', self.pose.yaw,
                                                    self.root_yaw)
            except ValueError as exc:
                self._fallar_activo(f'orientacion_N0_no_coherente:{exc}', now)
                return
            if not exits or regreso not in exits:
                self._fallar_activo('topologia_de_aperturas_N0_incompatible', now)
                return
            geometric = ObservacionCruce(
                self.pose.yaw,
                frente=('frente' in available_robot),
                izquierda=('izquierda' in available_robot),
                atras=('atras' in available_robot),
                derecha=('derecha' in available_robot))
            after_candidate = [row for row in self.odom_history
                               if row.pose.recibido_s > adapter._centro_candidato_s]
            fresh_rest = [row.pose for row in after_candidate
                          if abs(row.pose.v) <= UMBRAL_REPOSO_V
                          and abs(row.pose.omega) <= UMBRAL_REPOSO_W
                          and 0 <= now-row.pose.recibido_s <= MAX_EDAD]
            scans = tuple(t for _, _, t in list(self.scan_history)[-MUESTRAS:])
            if len(fresh_rest) < MUESTRAS or len(scans) < MUESTRAS:
                self._fallar_activo('muestras_frescas_de_llegada_N0_insuficientes', now)
                return
            llegada = DatosLlegada(
                id_nodo='N0', salidas=exits, salida_regreso=regreso,
                centro=center, geometria=geometric,
                controlador_confirma_llegada=True, robot_detenido_confirmado=True,
                scans_s=scans, poses_reposo=tuple(fresh_rest[-MUESTRAS:]),
                sesion_id=self.session_id)
            evento = adapter.evento_completado(llegada, now)
            resultado = self.ejecutor_dfs.procesar_eventos((evento,))
            self._publicar_evento(
                'completada' if resultado.estado is EstadoEjecutor.CONFIRMADO else 'fallida',
                'PARADA_CENTRO', evento.instante_s, resultado.detalle)
            self._publicar_twist(0.0, 0.0)
            self.transition_finished = resultado.estado is EstadoEjecutor.CONFIRMADO
            self.mode = 'completado' if self.transition_finished else 'fallo'
            self.arrivals_confirmed += int(self.transition_finished)
            self.report = {
                'resultado': self.mode, 'motivo': resultado.detalle,
                'llegadas_confirmadas': getattr(self, 'arrivals_confirmed', 0),
                'secuencia': ['N0→N1', 'N1→N0'] if self.transition_finished else ['N0→N1'],
                'nodos_dfs': tuple(self.orq.dfs.nodos),
                'pila_dfs': tuple(self.orq.dfs.pila),
                'tercera_transicion_iniciada': False,
                'parada_fisica_confirmada': self.transition_finished,
                'sesion_id': self.session_id,
            }

        def _fallar_activo(self, motivo, now):
            if self.transition_finished:
                return
            self.stop_reason = motivo
            self.stop_requested = True
            self.stop_requested_s = now
            self.stopper.iniciar(self.odom_seq)
            # Bloquear la ruta activa antes de ejecutar cualquier código de
            # cierre que pueda volver a fallar.
            self.mode = 'deteniendo_tras_fallo'
            self.report = {
                'resultado': 'fallo', 'motivo': motivo,
                'causa_original_fallo': motivo,
                'parada_fisica_confirmada': False,
                'nodos_dfs': tuple(self.orq.dfs.nodos)
                    if getattr(self.orq, 'dfs', None) is not None else (),
                'sesion_id': self.session_id,
            }
            if getattr(self, 'arrivals_confirmed', 0):
                self.report['llegadas_confirmadas'] = self.arrivals_confirmed
            try:
                self._publicar_twist(0.0, 0.0)
            except Exception as exc:
                self.report['error_al_solicitar_cero'] = (
                    f'{type(exc).__name__}: {exc}')
            if self.adapter is not None and self.order is not None:
                try:
                    evento = self.adapter.parada_emergencia(now, motivo)
                    if self.ejecutor_dfs is not None:
                        self.ejecutor_dfs.procesar_eventos((evento,))
                    self._publicar_evento('fallida', self.adapter.core.estado,
                                          now, motivo)
                except Exception as exc:
                    self.report['error_al_invalidar_transicion'] = (
                        f'{type(exc).__name__}: {exc}')
                try:
                    live = self.orq.supervisor.estado_actual()
                    if live.estado == 'en_curso':
                        self.orq.fallar(self.order.id_maniobra,
                                        'fallo_controlador', tiempo_s=now)
                    self.report['transaccion_bloqueada'] = (
                        self.orq.supervisor.estado_actual().estado == 'bloqueado')
                except Exception as exc:
                    self.report['error_al_bloquear_supervisor'] = (
                        f'{type(exc).__name__}: {exc}')

        def _capturar_excepcion(self, exc, now):
            causa = f'excepcion_inesperada:{type(exc).__name__}: {exc}'
            if self.mode in ('activo_transicion_unica', 'activo_ida_vuelta'):
                self._fallar_activo(causa, now)
                return
            if self.mode in ('deteniendo_tras_fallo',
                             'fallo_parada_no_verificable'):
                if self.report is not None:
                    self.report['error_durante_parada'] = causa
                try:
                    self._publicar_twist(0.0, 0.0)
                except Exception as error_cero:
                    if self.report is not None:
                        self.report['error_al_solicitar_cero'] = (
                            f'{type(error_cero).__name__}: {error_cero}')
                return
            if self.args.mover and self.publisher is not None:
                try:
                    self._publicar_twist(0.0, 0.0)
                except Exception as error_cero:
                    causa += (f'; tambien_fallo_solicitud_cero:'
                              f'{type(error_cero).__name__}: {error_cero}')
            self._terminar_sin_movimiento(causa)

        def _terminar_sin_movimiento(self, motivo):
            self.mode = 'fallo_preflight'
            self.transition_finished = True
            self.report = {'resultado': 'sin_movimiento', 'motivo': motivo,
                           'causa_original_fallo': motivo,
                           'publica_cmd_vel': self.publisher is not None,
                           'sesion_id': self.session_id}
            self.get_logger().error(motivo)

        def on_timer(self):
            try:
                self._on_timer_impl()
            except Exception as exc:
                self._capturar_excepcion(exc, time.monotonic())

        def _on_timer_impl(self):
            now = time.monotonic()
            self._detectar_n0()
            if (args.mover and limite_temporal_aplica(self.mode)
                    and limite_temporal_activo_vencido(
                        self.active_started_s,
                        now,
                        (getattr(args, 'tiempo_max_global', 240.0)
                         if getattr(args, 'modo', 'una_transicion') == 'ida_vuelta'
                         else args.duracion))):
                if self.mode in ('activo_transicion_unica', 'activo_ida_vuelta'):
                    self._fallar_activo('limite_temporal_activo_excedido', now)
                else:
                    self._terminar_sin_movimiento(
                        'limite_temporal_activo_excedido_antes_del_despacho')
                return
            if self.mode == 'pasivo_orden_preparada':
                if self.orq is not None and self.order is not None:
                    try:
                        live = self.orq.verificar_tiempo(self.order.id_maniobra,
                                                        tiempo_s=now)
                        if live.estado != 'en_curso':
                            self.mode = 'pasivo_reserva_vencida'
                            self.transition_finished = True
                            self.report = {'resultado': 'orden_pasiva_expirada',
                                           'confirma_llegada': False,
                                           'sesion_id': self.session_id}
                            return
                    except (ValueError, RuntimeError):
                        self.mode = 'pasivo_verificacion_fallida'
                        self.transition_finished = True
                        self.report = {'resultado': 'orden_pasiva_bloqueada',
                                       'confirma_llegada': False,
                                       'sesion_id': self.session_id}
                        return
                if now - self.started_at >= args.duracion:
                    self.mode = 'pasivo_finalizado'
                    self.transition_finished = True
                    self.report = {'resultado': 'observacion_pasiva_completada',
                                   'orden_preparada': True,
                                   'publica_cmd_vel': False,
                                   'confirma_llegada': False,
                                   'sesion_id': self.session_id}
                return
            if not args.mover:
                if self.root_ready and self.mode == 'pasivo':
                    self._preparar_transicion(now)
                elif now - self.started_at >= args.duracion:
                    self.mode = 'pasivo_finalizado'
                    self.transition_finished = True
                    self.report = {'resultado': 'diagnostico_pasivo_completado',
                                   'n0_reconocido': self.root_ready,
                                   'orden_preparada': False,
                                   'publica_cmd_vel': False,
                                   'confirma_llegada': False,
                                   'sesion_id': self.session_id}
                return
            if self.mode == 'activo_preflight' and self.root_ready:
                self._crear_publicador_y_preflight(now)
                return
            if self.mode == 'activo_espera_puente':
                if not self.recent(now) or not self._frames_compatibles():
                    self._terminar_sin_movimiento('sensores_o_sesion_invalidos_en_preflight')
                    return
                if self._crear_publicador_y_preflight(now):
                    self._preparar_transicion(now)
                return
            if self.mode in ('activo_transicion_unica', 'activo_ida_vuelta'):
                if not self.recent(now) or not self._frames_compatibles():
                    self._fallar_activo('perdida_o_incompatibilidad_de_sensores', now)
                    return
                try:
                    tiempo = self.orq.verificar_tiempo(self.order.id_maniobra,
                                                       tiempo_s=now)
                except (ValueError, RuntimeError):
                    self._fallar_activo('reloj_o_reserva_invalida', now)
                    return
                if tiempo.estado != 'en_curso':
                    self._fallar_activo('timeout_sin_eventos_esperados', now)
                    return
                if not self._autoridad_cmd_vel_ok():
                    self._fallar_activo('perdida_de_autoridad_unica_cmd_vel', now)
                    return
                (v, w), finished = self.adapter.paso(now)
                drain = getattr(self.adapter, 'drenar_eventos', None)
                if callable(drain):
                    eventos_retorno = drain()
                    if eventos_retorno:
                        evento_resultado = self.ejecutor_dfs.procesar_eventos(eventos_retorno)
                        if evento_resultado.estado is not EstadoEjecutor.EJECUTANDO:
                            self._fallar_activo('evento_retorno_rechazado:' + evento_resultado.detalle, now)
                            return
                if self.adapter.core.command_sequence != self._published_command_sequence:
                    self._published_command_sequence = self.adapter.core.command_sequence
                    # Toda velocidad no nula exige de nuevo reserva y autoridad viva.
                    if (abs(v) > 1e-10 or abs(w) > 1e-10):
                        live = self.orq.supervisor.estado_actual()
                        if live.estado != 'en_curso' or not self._autoridad_cmd_vel_ok():
                            self._fallar_activo('precondiciones_perdidas_antes_de_publicar', now)
                            return
                    self._publicar_twist(v, w)
                if self.adapter.fracaso:
                    self._fallar_activo(self.adapter.core.motivo, now)
                elif self.adapter.terminal:
                    self._completar_transicion(now)
                elif finished:
                    self._fallar_activo(
                        'adaptador_finalizo_sin_llegada_terminal_validable', now)
                elif self.adapter.core.estado != self.last_controller_state:
                    self.last_controller_state = self.adapter.core.estado
                    self._publicar_evento('estado', self.last_controller_state, now,
                                          self.adapter.core.motivo)
                return
            if self.mode in ('deteniendo_tras_fallo',
                             'fallo_parada_no_verificable'):
                # Reiterar la orden de cero mientras el publicador exista. El
                # plazo no reemplaza una observación física posterior.
                self._publicar_twist(0.0, 0.0)
                if self.mode == 'fallo_parada_no_verificable':
                    # El estado terminal de seguridad no habilita despacho ni
                    # abandona la autoridad de cero: queda a la espera de que
                    # una persona intervenga y detenga el proceso.
                    return
                estado_parada = estado_confirmacion_parada(
                    self.stop_confirmed, self.stop_requested_s, now)
                if estado_parada == 'confirmada':
                    self.mode = 'fallo_detencion_confirmada'
                    self.transition_finished = True
                    self.report['parada_fisica_confirmada'] = True
                elif estado_parada == 'no_verificable':
                    self.mode = 'fallo_parada_no_verificable'
                    self.report.update({
                        'resultado': 'parada_no_verificable',
                        'parada_fisica_confirmada': False,
                        'intervencion_requerida': True,
                        'despacho_bloqueado': True,
                        'canal_control_disponible': (
                            self.publisher is not None
                            and self.publisher.get_subscription_count() > 0),
                    })
                    self.get_logger().error(
                        'Parada no verificable dentro del plazo; bloqueo mantenido, '
                        'se requiere intervención')
                return

        def finalizado(self):
            return self.transition_finished

    return NodoEjecutorDFS


def ejecutar(args):
    import rclpy
    Nodo = _crear_nodo(args)
    rclpy.init()
    nodo = Nodo()
    try:
        while rclpy.ok() and not nodo.finalizado():
            rclpy.spin_once(nodo, timeout_sec=.05)
    except KeyboardInterrupt:
        if args.mover and nodo.mode in ('activo_transicion_unica', 'activo_ida_vuelta'):
            nodo._fallar_activo('interrupcion_usuario', time.monotonic())
            while rclpy.ok() and not nodo.finalizado():
                rclpy.spin_once(nodo, timeout_sec=.05)
    except Exception as exc:
        nodo._capturar_excepcion(exc, time.monotonic())
        while (args.mover and rclpy.ok() and not nodo.finalizado()):
            try:
                rclpy.spin_once(nodo, timeout_sec=.05)
            except Exception as error_parada:
                nodo._capturar_excepcion(error_parada, time.monotonic())
                time.sleep(.05)
    finally:
        if nodo.report is None:
            nodo.report = {'resultado': nodo.mode, 'sesion_id': nodo.session_id}
        if nodo.publisher is not None and rclpy.ok():
            for _ in range(MUESTRAS):
                try:
                    nodo._publicar_twist(0.0, 0.0)
                except Exception as exc:
                    if nodo.report is not None:
                        nodo.report['error_al_publicar_cero_en_cierre'] = (
                            f'{type(exc).__name__}: {exc}')
                    break
                # No spin aquí: podría reentrar al callback activo durante el
                # cierre. Dar tiempo al transporte a entregar los ceros.
                time.sleep(.02)
        print(json.dumps(nodo.report, ensure_ascii=False, indent=2))
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if nodo.report.get('resultado') not in (
        'fallo', 'fallo_preflight', 'parada_no_verificable') else 2


def construir_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mover', action='store_true',
                        help='Autoriza el movimiento activo tras preflight')
    parser.add_argument('--modo', choices=('una_transicion', 'ida_vuelta'),
                        default='una_transicion',
                        help='una_transicion conserva el ensayo anterior; ida_vuelta ejecuta N0→N1→N0')
    parser.add_argument('--duracion', type=float, default=15.0,
                        help='Límite global del modo pasivo o de la única transición (1–120 s)')
    parser.add_argument('--tiempo-max-global', type=float, default=240.0,
                        help='Límite global separado para --modo ida_vuelta (máximo 240 s)')
    return parser


def main():
    parser = construir_parser()
    args = parser.parse_args()
    if not (math.isfinite(args.duracion) and 1.0 <= args.duracion <= MAX_TIEMPO):
        parser.error('--duracion debe estar entre 1 y 120 s')
    if not (math.isfinite(args.tiempo_max_global)
            and 120.0 <= args.tiempo_max_global <= 240.0):
        parser.error('--tiempo-max-global debe estar entre 120 y 240 s')
    return ejecutar(args)


if __name__ == '__main__':
    raise SystemExit(main())
