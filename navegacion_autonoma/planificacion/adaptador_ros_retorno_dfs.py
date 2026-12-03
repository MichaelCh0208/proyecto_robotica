"""Adaptador centralizado para el retroceso DFS N1→N0.

No crea nodos ni publicadores. Reutiliza los ajustes de pared y el detector de
bordes de Fase 5, el reconocimiento geométrico de centro de Fase 4 y los
umbrales longitudinales del core DFS. El nodo ROS central sigue siendo la
única autoridad sobre /cmd_vel.
"""
from __future__ import annotations

from collections import deque
import math
import statistics
import sys
from pathlib import Path

try:
    from .adaptadores_maniobra import EventoAdaptador, TipoEventoAdaptador
    from .contrato_maniobras_dfs import ManiobraRelativa, OrdenManiobra
    from .reconocimiento_cruce_centro import ReconocedorN0EnSesion
    from .seguimiento_pasillo_core import (
        MAX_AVANCE, MAX_EDAD, MAX_TIEMPO, MUESTRAS, UMBRAL_REPOSO_V, UMBRAL_REPOSO_W,
        comando_control,
    )
except ImportError:
    from adaptadores_maniobra import EventoAdaptador, TipoEventoAdaptador
    from contrato_maniobras_dfs import ManiobraRelativa, OrdenManiobra
    from reconocimiento_cruce_centro import ReconocedorN0EnSesion
    from seguimiento_pasillo_core import (
        MAX_AVANCE, MAX_EDAD, MAX_TIEMPO, MUESTRAS, UMBRAL_REPOSO_V, UMBRAL_REPOSO_W,
        comando_control,
    )

MAX_GIRO_S = 23.0
MAX_ADQUISICION_PAREDES_S = 3.0
MIN_ESPACIO_GIRO_M = 0.30
MAX_DERIVA_GIRO_M = 0.045
MAX_GIRO_RAD = math.radians(195.0)
TOL_GIRO_RAD = math.radians(1.0)
TOL_RUMBO_FINAL_RAD = math.radians(5.0)
TOL_BORDES_M = 0.08
TOL_ESTABILIDAD_BORDES_M = 0.05
TOL_CENTRO_M = 0.025
ANCHO_PASILLO_M = 0.80


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def salida_robot_a_topologia(salida_robot: str, yaw_robot: float,
                             yaw_topologia: float, *, tolerancia_rad=math.radians(12)):
    """Transforma una etiqueta relativa al robot a los ejes fijos del nodo.

    Rechaza rumbos que no caigan sobre uno de los cuatro ejes topológicos.
    """
    dirs = ('frente', 'izquierda', 'atras', 'derecha')
    if salida_robot not in dirs or not all(math.isfinite(x) for x in
                                            (yaw_robot, yaw_topologia)):
        raise ValueError('direccion_o_rumbo_invalido')
    rel = dirs.index(salida_robot)
    yaw_salida = yaw_robot + rel * math.pi / 2.0
    cuarto = round(_wrap(yaw_salida - yaw_topologia) / (math.pi / 2.0))
    if abs(_wrap(yaw_salida - yaw_topologia - cuarto * math.pi / 2.0)) > tolerancia_rad:
        raise ValueError('salida_no_alineada_con_topologia')
    return dirs[cuarto % 4]


def salidas_robot_a_topologia(salidas_robot, yaw_robot: float, yaw_topologia: float):
    """Rota la disponibilidad observada sin asociar por geometría solamente."""
    dirs = ('frente', 'izquierda', 'atras', 'derecha')
    offset = round(_wrap(yaw_robot - yaw_topologia) / (math.pi / 2.0))
    if abs(_wrap(yaw_robot - yaw_topologia - offset * math.pi / 2.0)) > math.radians(12):
        raise ValueError('orientacion_robot_no_coherente_con_topologia')
    if any(direction not in dirs for direction in salidas_robot):
        raise ValueError('salida_relativa_desconocida')
    mapped = {dirs[(dirs.index(direction) + offset) % 4]
              for direction in salidas_robot}
    return tuple(direction for direction in dirs if direction in mapped)


def _pose(odom):
    p, q = odom.pose.pose.position, odom.pose.pose.orientation
    n2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
    if not math.isfinite(n2) or not 0.5 < n2 < 1.5:
        raise ValueError('cuaternion_odom_invalido_durante_retorno')
    n = math.sqrt(n2)
    x, y, z, w = q.x/n, q.y/n, q.z/n, q.w/n
    yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    return float(p.x), float(p.y), yaw


def _geometria_fase5():
    control = Path(__file__).resolve().parents[1] / 'control'
    if str(control) not in sys.path:
        sys.path.insert(0, str(control))
    from soporte_integracion.geometria_cruce import (
        borde_proximo, proyectar_borde_en_odom, frontal, referencia_lateral,
    )
    from soporte_integracion.recuperacion_pasillo_l_v2 import (
        recta_pared_derecha, recta_pared_izquierda, paredes_compatibles,
    )
    from aproximacion_cruce_cuatro_direcciones import obstaculo_cercano
    return (borde_proximo, proyectar_borde_en_odom, frontal, referencia_lateral,
            recta_pared_derecha, recta_pared_izquierda,
            paredes_compatibles, obstaculo_cercano)


class _CoreRetorno:
    def __init__(self):
        self.estado = 'ESPERA_REPOSO_GIRO'
        self.motivo = 'retroceso_dfs_preparado'
        self.last_cmd = (0.0, 0.0)
        self.command_sequence = 0
        self.finalizado = False

    def comando(self, v=0.0, w=0.0):
        self.last_cmd = float(v), float(w)
        self.command_sequence += 1


class AdaptadorROSRetornoDFS:
    """Giro + pasillo + bordes inversos + centrado, sin autoridad ROS propia."""
    def __init__(self, *, session_id, rumbo_n0_rad, centro_n0, ancho_pasillo_m=.80,
                 reloj=None):
        if not session_id or not math.isfinite(rumbo_n0_rad):
            raise ValueError('sesion_o_rumbo_n0_invalido')
        if not .55 <= ancho_pasillo_m <= 1.0:
            raise ValueError('ancho_pasillo_no_validado')
        self.session_id = session_id
        self.rumbo_n0 = float(rumbo_n0_rad)
        self.centro_n0 = centro_n0
        self.ancho = float(ancho_pasillo_m)
        self.core = _CoreRetorno()
        self.scan = self.odom = None
        self.tscan = self.todom = None
        self.seq_scan = self.seq_odom = 0
        self._scan_id_evaluado = self._odom_id_evaluado = -1
        self._orden = None
        self._iniciada = False
        self._fallo = False
        self._geometria = None
        self._funciones = None
        self._racha_giro = 0
        self._t_giro_inicio = None
        self._t_giro_reposo = None
        self._xy_giro = None
        self._yaw_giro = None
        self._yaw_anterior = None
        self._acumulado = 0.0
        self._sentido_giro = None
        self._t_inicio = None
        self._yaw_retorno = None
        self._xy_retorno = None
        self._ref_lateral = None
        self._avance_inicio = None
        self._bordes = deque(maxlen=5)
        self._objetivo_centro = None
        self._paredes_faltan_desde = None
        self._corregir = False
        self._reconocedor = ReconocedorN0EnSesion()
        self._centro_candidato_s = None
        self._odom_candidato_seq = -1
        self._reposo_post_centro = 0
        self._ultimo_reposo_seq = -1
        self._pose_hist = deque(maxlen=MUESTRAS)
        self._last_event = None
        self._eventos = []
        self._reloj = reloj

    @property
    def terminal(self):
        return (self.core.estado == 'PARADA_CENTRO' and self._centro_candidato_s is not None
                and self._reposo_post_centro >= MUESTRAS
                and self._ahora() - self._centro_candidato_s >= .4)

    @property
    def fracaso(self):
        return self._fallo

    def _ahora(self):
        import time
        return self._reloj() if self._reloj is not None else time.monotonic()

    def recibir_scan(self, scan, recibido_s):
        self.scan, self.tscan = scan, float(recibido_s)
        self.seq_scan += 1

    def recibir_odom(self, odom, recibido_s):
        self.odom, self.todom = odom, float(recibido_s)
        self.seq_odom += 1
        try:
            pose = _pose(odom)
            self._pose_hist.append((self.seq_odom, pose, odom.twist.twist.linear.x,
                                    odom.twist.twist.angular.z, float(recibido_s)))
        except (ValueError, TypeError, AttributeError, OverflowError):
            pass

    @staticmethod
    def validar_preparacion_actual(scan, odom, tscan, todom, ahora_s,
                                   ancho_pasillo_m=.80):
        """Requiere scan/odom frescos, reposo, hueco de giro y paredes actuales."""
        if (scan is None or odom is None or tscan is None or todom is None
                or not all(math.isfinite(float(t)) for t in (tscan, todom, ahora_s))
                or not 0 <= ahora_s-tscan <= MAX_EDAD
                or not 0 <= ahora_s-todom <= MAX_EDAD):
            return False, 'evidencia_retorno_obsoleta'
        try:
            try:
                from .preflight_ros import scan_valido
            except ImportError:
                from preflight_ros import scan_valido
            if not scan_valido(scan.ranges, scan.range_min, scan.range_max,
                               scan.angle_increment):
                return False, 'scan_retorno_invalido'
            _pose(odom)
            tw = odom.twist.twist
            if (not math.isfinite(tw.linear.x) or not math.isfinite(tw.angular.z)
                    or abs(tw.linear.x) > UMBRAL_REPOSO_V
                    or abs(tw.angular.z) > UMBRAL_REPOSO_W):
                return False, 'reposo_retorno_no_confirmado'
            _, _, _, _, dr_fn, dl_fn, compatible_fn, obstacle_fn = _geometria_fase5()
            dr, dl = dr_fn(scan), dl_fn(scan)
            if not compatible_fn(dr, dl, ancho_pasillo_m):
                return False, 'geometria_de_pasillo_retorno_incompatible'
            minimum = obstacle_fn(scan)
            if minimum is None or minimum < MIN_ESPACIO_GIRO_M:
                return False, 'espacio_insuficiente_para_giro_180'
        except (ValueError, TypeError, AttributeError, OverflowError):
            return False, 'mediciones_de_preparacion_retorno_invalidas'
        return True, 'geometria_y_reposo_actuales_confirmados'

    def _geom(self):
        if self._funciones is None:
            self._funciones = _geometria_fase5()
        return self._funciones

    def _fallar(self, causa):
        self._fallo = True
        self.core.finalizado = True
        self.core.estado = 'FALLO_RETORNO'
        self.core.motivo = str(causa)
        self.core.comando()

    def iniciar(self, orden: OrdenManiobra, ahora_s):
        if self._iniciada:
            raise RuntimeError('retorno_ya_iniciado')
        if (orden.nodo_origen != 'N1' or orden.propuesta.destino_esperado != 'N0'
                or orden.propuesta.tipo != 'retroceder'
                or orden.maniobra_relativa is not ManiobraRelativa.RETORNO):
            raise ValueError('orden_no_es_el_retroceso_N1_N0')
        if self.odom is None or self.scan is None:
            raise ValueError('sensores_ausentes_al_iniciar_retorno')
        pose = _pose(self.odom)
        if abs(self.odom.twist.twist.linear.x) > UMBRAL_REPOSO_V or abs(
                self.odom.twist.twist.angular.z) > UMBRAL_REPOSO_W:
            raise ValueError('robot_no_esta_en_reposo_antes_del_giro')
        self._orden = orden
        self._iniciada = True
        self._t_inicio = float(ahora_s)
        self._xy_giro = pose[:2]
        self._yaw_giro = pose[2]
        self._yaw_anterior = pose[2]
        self._last_event = EventoAdaptador(
            orden.id_maniobra, TipoEventoAdaptador.INICIADA, ahora_s,
            'ESPERA_REPOSO_GIRO', session_id=self.session_id)
        return (self._last_event,)

    def _fresh(self, now):
        return (self.scan is not None and self.odom is not None
                and self.tscan is not None and self.todom is not None
                and 0 <= now-self.tscan <= MAX_EDAD
                and 0 <= now-self.todom <= MAX_EDAD)

    @staticmethod
    def _rest(odom):
        tw = odom.twist.twist
        return (math.isfinite(tw.linear.x) and math.isfinite(tw.angular.z)
                and abs(tw.linear.x) <= UMBRAL_REPOSO_V
                and abs(tw.angular.z) <= UMBRAL_REPOSO_W)

    def _state(self, state, now, detail=''):
        self.core.estado = state
        self.core.motivo = detail or state
        event = EventoAdaptador(self._orden.id_maniobra, TipoEventoAdaptador.ESTADO,
                                now, state, detail, session_id=self.session_id)
        self._eventos.append(event)
        return event

    def drenar_eventos(self):
        events = tuple(self._eventos)
        self._eventos.clear()
        return events

    def paso(self, ahora_s):
        now = float(ahora_s)
        if not self._iniciada or self.core.finalizado:
            return self.core.last_cmd, self.core.finalizado
        if now-self._t_inicio > MAX_TIEMPO:
            self._fallar('plazo_individual_de_retorno_excedido')
            return self.core.last_cmd, True
        if not self._fresh(now):
            self._fallar('lidar_u_odom_obsoletos_durante_retorno')
            return self.core.last_cmd, True
        try:
            return self._paso_vigente(now)
        except (ValueError, TypeError, AttributeError, IndexError,
                OverflowError, ArithmeticError) as exc:
            self._fallar(f'error_geometrico_retorno:{type(exc).__name__}:{exc}')
            return self.core.last_cmd, True

    def _paso_vigente(self, now):
        if self.core.estado == 'ESPERA_REPOSO_GIRO':
            return self._paso_pre_giro(now)
        if self.core.estado == 'GIRANDO_180':
            return self._paso_giro(now)
        if self.core.estado == 'PARADA_POST_180':
            return self._paso_post_giro(now)
        if self.core.estado == 'RECUPERAR_PAREDES':
            return self._paso_recuperar(now)
        if self.core.estado == 'BUSCAR_CRUCE':
            return self._paso_buscar_cruce(now)
        if self.core.estado == 'APROXIMAR':
            return self._paso_aproximar(now)
        if self.core.estado == 'PARADA_CENTRO':
            self.core.comando()
            if self.seq_odom != self._last_reposo_seq:
                self._last_reposo_seq = self.seq_odom
                if self.seq_odom > self._odom_candidato_seq and self._rest(self.odom):
                    self._reposo_post_centro += 1
                else:
                    self._reposo_post_centro = 0
            return self.core.last_cmd, self.terminal
        self._fallar('estado_retorno_desconocido')
        return self.core.last_cmd, True

    def _paso_pre_giro(self, now):
        self.core.comando()
        _, _, _, _, dr_fn, dl_fn, compatible_fn, obstacle_fn = self._geom()
        minimum = obstacle_fn(self.scan)
        dr, dl = dr_fn(self.scan), dl_fn(self.scan)
        if minimum is None or minimum < MIN_ESPACIO_GIRO_M:
            self._fallar('espacio_insuficiente_para_giro_180')
            return self.core.last_cmd, True
        if not compatible_fn(dr, dl, self.ancho):
            self._fallar('geometria_de_pasillo_incompatible_antes_del_giro')
            return self.core.last_cmd, True
        if not self._rest(self.odom):
            self._racha_giro = 0
            return self.core.last_cmd, False
        if self.seq_scan != self._scan_id_evaluado:
            self._scan_id_evaluado = self.seq_scan
            self._racha_giro += 1
        if self._racha_giro < MUESTRAS or now-self._t_inicio < .8:
            return self.core.last_cmd, False
        # Escoge el lado con mayor espacio observado; un retorno RETORNO no
        # codifica ni exige sentido físico de giro.
        left = [float(v) for i, v in enumerate(self.scan.ranges)
                if math.isfinite(float(v)) and math.radians(35) <=
                (self.scan.angle_min+i*self.scan.angle_increment) % (2*math.pi)
                <= math.radians(145)]
        right = [float(v) for i, v in enumerate(self.scan.ranges)
                 if math.isfinite(float(v)) and math.radians(215) <=
                 (self.scan.angle_min+i*self.scan.angle_increment) % (2*math.pi)
                 <= math.radians(325)]
        if min(len(left), len(right)) < 5:
            self._fallar('barridos_laterales_insuficientes_para_seleccionar_giro')
            return self.core.last_cmd, True
        self._sentido_giro = 1 if statistics.median(left) >= statistics.median(right) else -1
        self._xy_giro = _pose(self.odom)[:2]
        self._yaw_giro = _pose(self.odom)[2]
        self._yaw_anterior = self._yaw_giro
        self._acumulado = 0.0
        self._t_giro_inicio = now
        self.core.estado = 'GIRANDO_180'
        self.core.motivo = 'reposo_y_espacio_confirmados; giro_180_iniciado'
        return self.core.last_cmd, False

    def _paso_giro(self, now):
        _, _, _, _, _, _, _, obstacle_fn = self._geom()
        minimum = obstacle_fn(self.scan)
        if minimum is None or minimum < MIN_ESPACIO_GIRO_M:
            self._fallar('espacio_de_giro_perdido')
            return self.core.last_cmd, True
        pose = _pose(self.odom)
        if math.dist(pose[:2], self._xy_giro) > MAX_DERIVA_GIRO_M:
            self._fallar('deriva_traslacional_durante_giro')
            return self.core.last_cmd, True
        if now-self._t_giro_inicio > MAX_GIRO_S:
            self._fallar('tiempo_maximo_de_giro_excedido')
            return self.core.last_cmd, True
        if self.seq_odom != self._odom_id_evaluado:
            self._odom_id_evaluado = self.seq_odom
            delta = _wrap(pose[2]-self._yaw_anterior)
            if abs(delta) > math.radians(30):
                self._fallar('salto_odom_yaw_no_interpretable')
                return self.core.last_cmd, True
            self._acumulado += delta
            self._yaw_anterior = pose[2]
        progreso = self._sentido_giro*self._acumulado
        if progreso < math.radians(-4) or progreso > MAX_GIRO_RAD:
            self._fallar('sentido_o_magnitud_de_giro_invalida')
            return self.core.last_cmd, True
        restante = math.pi-progreso
        if restante <= TOL_GIRO_RAD:
            self.core.comando()
            self._t_giro_reposo = now
            event = EventoAdaptador(self._orden.id_maniobra,
                TipoEventoAdaptador.GIRO_COMPLETADO, now,
                'giro_180_odom_acumulado', session_id=self.session_id)
            self._eventos.append(event)
            self.core.estado = 'PARADA_POST_180'
            return self.core.last_cmd, False
        omega = .30 if restante > math.radians(20) else .10
        self.core.comando(0.0, self._sentido_giro*omega)
        return self.core.last_cmd, False

    def _paso_post_giro(self, now):
        self.core.comando()
        pose = _pose(self.odom)
        rest = self._rest(self.odom)
        if self.seq_odom != self._odom_id_evaluado:
            self._odom_id_evaluado = self.seq_odom
            self._reposo_post_centro = self._reposo_post_centro+1 if rest else 0
        if now-self._t_giro_reposo < .8 or not rest:
            return self.core.last_cmd, False
        if math.dist(pose[:2], self._xy_giro) > MAX_DERIVA_GIRO_M:
            self._fallar('deriva_traslacional_durante_reposo_post_giro')
            return self.core.last_cmd, True
        yaw_error = abs(_wrap(pose[2]-self._orden.rumbo_objetivo_rad))
        if yaw_error > TOL_RUMBO_FINAL_RAD:
            self._fallar('orientacion_final_de_giro_fuera_de_tolerancia')
            return self.core.last_cmd, True
        if self._reposo_post_centro < MUESTRAS:
            return self.core.last_cmd, False
        self._yaw_retorno = pose[2]
        self._xy_retorno = pose[:2]
        self._avance_inicio = 0.0
        self._t_inicio = now
        self._reposo_post_centro = 0
        self._last_reposo_seq = -1
        self.core.estado = 'RECUPERAR_PAREDES'
        self.core.motivo = 'giro_180_confirmado; recuperando_paredes_laterales'
        return self.core.last_cmd, False

    def _paso_recuperar(self, now):
        self.core.comando()
        if now-self._t_inicio > MAX_ADQUISICION_PAREDES_S:
            self._fallar('paredes_laterales_no_recuperadas_tras_giro')
            return self.core.last_cmd, True
        _, _, _, _, dr_fn, dl_fn, compatible_fn, _ = self._geom()
        dr, dl = dr_fn(self.scan), dl_fn(self.scan)
        if self.seq_scan != self._scan_id_evaluado:
            self._scan_id_evaluado = self.seq_scan
            self._racha_giro = (self._racha_giro+1 if compatible_fn(dr, dl, self.ancho)
                                else 0)
        if self._racha_giro >= MUESTRAS:
            self._state('BUSCAR_CRUCE', now,
                        'referencias_laterales_recuperadas; buscando_bordes_inversos')
            return self.core.last_cmd, False
        return self.core.last_cmd, False

    def _avance_y_lateral(self, pose):
        dx, dy = pose[0]-self._xy_retorno[0], pose[1]-self._xy_retorno[1]
        cs, sn = math.cos(self._yaw_retorno), math.sin(self._yaw_retorno)
        return dx*cs+dy*sn, -dx*sn+dy*cs

    def _proyeccion_odom(self, pose):
        return pose[0]*math.cos(self._yaw_retorno)+pose[1]*math.sin(self._yaw_retorno)

    def _seguridad_pasillo(self, now):
        _, _, front_fn, _, dr_fn, dl_fn, compatible_fn, obstacle_fn = self._geom()
        front, minimum = front_fn(self.scan), obstacle_fn(self.scan)
        if minimum is None or minimum <= .20:
            raise ValueError('obstaculo_en_envolvente_de_seguridad')
        if front is None or (math.isfinite(front) and front < .45):
            raise ValueError('separacion_frontal_insuficiente_o_invalida')
        pose = _pose(self.odom)
        advance, lateral = self._avance_y_lateral(pose)
        yaw_error = _wrap(pose[2]-self._yaw_retorno)
        if advance < -.03 or advance > MAX_AVANCE:
            raise ValueError('limite_odom_retorno_excedido')
        if abs(lateral) > .12 or abs(yaw_error) > math.radians(12):
            raise ValueError('deriva_lateral_o_yaw_excesiva_en_retorno')
        dr, dl = dr_fn(self.scan), dl_fn(self.scan)
        compatible = compatible_fn(dr, dl, self.ancho)
        return advance, lateral, yaw_error, front, dr, dl, compatible

    def _actualizar_bordes(self, dr, dl, now):
        borde_fn, project_fn, _, _, _, _, _, _ = self._geom()
        bi = borde_fn(self.scan, 'izquierda', dl[0]) if dl is not None else None
        bd = borde_fn(self.scan, 'derecha', dr[0]) if dr is not None else None
        if self.seq_scan == self._scan_id_evaluado:
            return
        self._scan_id_evaluado = self.seq_scan
        if bi is None or bd is None:
            self._bordes.clear()
            return
        si = project_fn(self.odom, self._yaw_retorno, -.035+bi[0])
        sd = project_fn(self.odom, self._yaw_retorno, -.035+bd[0])
        if abs(si-sd) > TOL_BORDES_M:
            self._bordes.clear()
            return
        self._bordes.append((si, sd))
        if len(self._bordes) < MUESTRAS:
            return
        left = [pair[0] for pair in self._bordes]
        right = [pair[1] for pair in self._bordes]
        if (max(left)-min(left) > TOL_ESTABILIDAD_BORDES_M
                or max(right)-min(right) > TOL_ESTABILIDAD_BORDES_M):
            self._bordes.clear()
            return
        edge = (statistics.median(left)+statistics.median(right))/2.0
        center = edge+self.ancho/2.0
        current = self._proyeccion_odom(_pose(self.odom))
        remaining = center-current
        if not .30 <= remaining <= MAX_AVANCE:
            raise ValueError('centro_detectado_fuera_del_alcance_topologico')
        self._objetivo_centro = center
        self._state('APROXIMAR', now,
                    f'bordes_inversos_confirmados; centro_estimado_m={remaining:.3f}')

    def _paso_buscar_cruce(self, now):
        advance, lateral, yaw_error, front, dr, dl, compatible = self._seguridad_pasillo(now)
        if not compatible and self._paredes_faltan_desde is None:
            self._paredes_faltan_desde = now
        if compatible:
            self._paredes_faltan_desde = None
        # El detector inverso puede ver las transiciones de borde cuando las
        # rectas ajustadas empiezan a perder inliers, como en Fase 5.3.
        _, _, _, ref_lateral, _, _, _, _ = self._geom()
        d_left = dl[0] if dl is not None else ref_lateral(self.scan, 'izquierda')
        d_right = dr[0] if dr is not None else ref_lateral(self.scan, 'derecha')
        if self.seq_scan != self._scan_id_evaluado and (d_left is not None or d_right is not None):
            self._actualizar_bordes(dr or (d_right, 0.0, 0),
                                    dl or (d_left, 0.0, 0), now)
        if self._objetivo_centro is not None:
            return self._paso_aproximar(now)
        if not compatible:
            if (self._paredes_faltan_desde is not None
                    and now-self._paredes_faltan_desde > MAX_ADQUISICION_PAREDES_S):
                self._fallar('geometria_lateral_no_se_recupera_durante_retorno')
                return self.core.last_cmd, True
            if d_left is None and d_right is None:
                self.core.comando()
                return self.core.last_cmd, False
            if abs(lateral) > .065 or abs(yaw_error) > math.radians(8):
                self._fallar('deriva_en_region_de_apertura')
                return self.core.last_cmd, True
            # Velocidad de precaución DFS mientras atraviesa la apertura.
            self.core.comando(.015, max(-.12, min(.12, -1.3*yaw_error-2*lateral)))
            return self.core.last_cmd, False
        if abs(lateral) > .065 or abs(yaw_error) > math.radians(8):
            self._fallar('error_lateral_o_angular_excesivo_en_retorno')
            return self.core.last_cmd, True
        self._corregir = self._corregir or abs(lateral) > .015 or abs(yaw_error) > math.radians(2)
        ey = (dl[0]-dr[0])/2.0
        et = (dl[1]+dr[1])/2.0
        # Reutiliza la ley y las consignas del core DFS: 0.030/0.015 m/s.
        self.core.comando(*comando_control(ey, et, front, dl[0], dr[0], self._corregir)[:2])
        return self.core.last_cmd, False

    def _paso_aproximar(self, now):
        advance, lateral, yaw_error, front, dr, dl, compatible = self._seguridad_pasillo(now)
        pose = _pose(self.odom)
        remaining_odom = self._objetivo_centro-self._proyeccion_odom(pose)
        from .reconocimiento_cruce_centro import evaluar_geometria_cruce_centro
        geometry = evaluar_geometria_cruce_centro(self.scan)
        bordes = geometry.get('bordes', {})
        center_robot = bordes.get('centro_robot_xy_m') if bordes.get('validos') else None
        if center_robot is not None:
            dx, dy = center_robot
            if dx < -TOL_CENTRO_M:
                self._fallar('sobrepaso_del_centro_de_cruce')
                return self.core.last_cmd, True
            if abs(dx) > TOL_CENTRO_M:
                v = .015 if dx > 0 else 0.0
            else:
                v = 0.0
            w = max(-.12, min(.12, 2.0*dy-1.3*yaw_error))
            if abs(dy) <= TOL_CENTRO_M and abs(yaw_error) <= math.radians(2):
                w = 0.0
        else:
            if remaining_odom < -.025:
                self._fallar('sobrepaso_del_centro_odom_y_geometria_ausente')
                return self.core.last_cmd, True
            v = .012 if remaining_odom > TOL_CENTRO_M else 0.0
            w = max(-.12, min(.12, -1.3*yaw_error-2.0*lateral))
        self.core.comando(v, w)
        ready = False
        if self.seq_scan != self._scan_id_evaluado:
            self._scan_id_evaluado = self.seq_scan
            ready, _ = self._reconocedor.observar_scan(
                self.scan, reposo=self._rest(self.odom), pose_estable=self._pose_estable())
        if ready:
            if center_robot is None or max(abs(center_robot[0]), abs(center_robot[1])) > TOL_CENTRO_M:
                return self.core.last_cmd, False
            self.core.comando()
            self._eventos.append(EventoAdaptador(
                self._orden.id_maniobra, TipoEventoAdaptador.TRAMO_COMPLETADO,
                now, 'bordes_inversos_y_centro_geometrico_confirmados',
                session_id=self.session_id))
            self._state('PARADA_CENTRO', now,
                        'N0_geometria_centrada_reconocida; verificando_reposo_posterior')
            self._centro_candidato_s = now
            self._odom_candidato_seq = self.seq_odom
            self._reposo_post_centro = 0
            self._last_reposo_seq = -1
            return self.core.last_cmd, False
        if not geometry.get('valido') and self._objetivo_centro is None:
            self._fallar('cruce_no_reconocible_y_sin_objetivo_de_bordes')
            return self.core.last_cmd, True
        return self.core.last_cmd, False

    def _pose_estable(self):
        if len(self._pose_hist) < MUESTRAS:
            return False
        latest = self._pose_hist[-1][1]
        return (max(math.hypot(row[1][0]-latest[0], row[1][1]-latest[1])
                    for row in self._pose_hist) <= .01
                and max(abs(_wrap(row[1][2]-latest[2])) for row in self._pose_hist)
                <= math.radians(8))

    def evento_completado(self, llegada, ahora_s):
        if not self.terminal:
            raise RuntimeError('centro_n0_no_confirmado_por_muestras_actuales')
        return EventoAdaptador(self._orden.id_maniobra, TipoEventoAdaptador.COMPLETADA,
                               self._centro_candidato_s, 'PARADA_CENTRO', llegada,
                               self.session_id)

    def parada_emergencia(self, ahora_s, motivo):
        self._fallar(motivo)
        return EventoAdaptador(self._orden.id_maniobra, TipoEventoAdaptador.FALLIDA,
                               ahora_s, detalle=motivo, session_id=self.session_id)

