"""Ejecutor offline DFS dirigido por eventos.

El ejecutor coordina preparación, reserva viva, adaptador y validación
independiente. No publica velocidades ni contiene dependencias ROS.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum
import json
import math
from types import MappingProxyType
from typing import Optional

try:
    from .adaptadores_maniobra import (
        AdaptadorManiobra, DatosLlegada, EventoAdaptador, TipoEventoAdaptador,
    )
    from .contrato_maniobras_dfs import (
        EvidenciaPreparacion, EstadoPreparacion, OrdenManiobra, ResultadoPreparacion,
        TOLERANCIA_ANGULAR_GRADOS, normalizar_angulo, preparar_maniobra,
        traducir_orientaciones,
    )
    from .orquestador_dfs import OrquestadorDFS, ResultadoOrquestacion
    from .validacion_llegada_ros import ValidadorLlegada
    from .validador_callejon_terminal import EstadoCallejon, ResultadoCallejon
except ImportError:
    from adaptadores_maniobra import (
        AdaptadorManiobra, DatosLlegada, EventoAdaptador, TipoEventoAdaptador,
    )
    from contrato_maniobras_dfs import (
        EvidenciaPreparacion, EstadoPreparacion, OrdenManiobra, ResultadoPreparacion,
        TOLERANCIA_ANGULAR_GRADOS, normalizar_angulo, preparar_maniobra,
        traducir_orientaciones,
    )
    from orquestador_dfs import OrquestadorDFS, ResultadoOrquestacion
    from validacion_llegada_ros import ValidadorLlegada
    from validador_callejon_terminal import EstadoCallejon, ResultadoCallejon


class EstadoEjecutor(str, Enum):
    INACTIVO = 'inactivo'
    PREPARADO = 'preparado'
    EJECUTANDO = 'ejecutando'
    VALIDANDO_LLEGADA = 'validando_llegada'
    CONFIRMADO = 'confirmado'
    BLOQUEADO = 'bloqueado'
    CANCELADO = 'cancelado'


@dataclass(frozen=True)
class ResultadoEjecucion:
    estado: EstadoEjecutor
    id_maniobra: Optional[str]
    detalle: str
    resultado_orquestador: Optional[ResultadoOrquestacion] = None


def _copiar_evidencia(e: EvidenciaPreparacion) -> EvidenciaPreparacion:
    return replace(e, salidas_disponibles=tuple(e.salidas_disponibles),
                   rumbos_salidas_rad=MappingProxyType(dict(e.rumbos_salidas_rad)))


def _firma_decision(e: EvidenciaPreparacion) -> tuple:
    """Campos que determinan la maniobra, congelados al preparar la orden."""
    return (e.sesion_odom, e.nodo_actual, tuple(e.salidas_disponibles),
            float(e.rumbo_actual_rad),
            tuple(sorted((str(k), float(v)) for k, v in e.rumbos_salidas_rad.items())),
            e.pose_vigente, e.scan_vigente, e.geometria_valida, e.robot_detenido,
            e.maniobra_incompatible_activa)


def _evidencia_decision_compatible(preparada: EvidenciaPreparacion,
                                   actual: EvidenciaPreparacion,
                                   orden: OrdenManiobra) -> bool:
    """Tolera ruido dentro del criterio angular existente sin cambiar topología."""
    try:
        if (actual.sesion_odom != preparada.sesion_odom
                or actual.nodo_actual != preparada.nodo_actual
                or tuple(actual.salidas_disponibles) != tuple(preparada.salidas_disponibles)
                or set(actual.rumbos_salidas_rad) != set(preparada.rumbos_salidas_rad)
                or actual.pose_vigente is not True or actual.scan_vigente is not True
                or actual.geometria_valida is not True or actual.robot_detenido is not True
                or actual.maniobra_incompatible_activa is not False):
            return False
        limite = math.radians(TOLERANCIA_ANGULAR_GRADOS)
        if abs(normalizar_angulo(
                actual.rumbo_actual_rad - preparada.rumbo_actual_rad)) > limite:
            return False
        for salida in preparada.rumbos_salidas_rad:
            if abs(normalizar_angulo(actual.rumbos_salidas_rad[salida]
                                     - preparada.rumbos_salidas_rad[salida])) > limite:
                return False
        delta, relativa = traducir_orientaciones(
            actual.rumbo_actual_rad, actual.rumbos_salidas_rad[orden.salida_dfs])
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        return False
    return (relativa is orden.maniobra_relativa
            and abs(normalizar_angulo(delta - orden.giro_relativo_rad)) <= limite)


class EjecutorDFS:
    """FSM central; la salida DFS se traduce según el rumbo odométrico actual."""
    def __init__(self, orquestador: OrquestadorDFS, adaptador: AdaptadorManiobra,
                 *, exigir_sesion_eventos: bool = False):
        self.orquestador = orquestador
        self.adaptador = adaptador
        self.exigir_sesion_eventos = exigir_sesion_eventos
        self.estado = EstadoEjecutor.INACTIVO
        self._orden: Optional[OrdenManiobra] = None
        self._firma_preparada: Optional[tuple] = None
        self._ultimo_evento_s = float('-inf')
        self._eventos_controlador: list[EventoAdaptador] = []
        self._inicio_recibido = False

    def preparar(self, resultado: ResultadoOrquestacion,
                 evidencia: EvidenciaPreparacion, *, ahora_s: float) -> ResultadoPreparacion:
        if self.estado not in (EstadoEjecutor.INACTIVO, EstadoEjecutor.CONFIRMADO):
            return ResultadoPreparacion(EstadoPreparacion.RECHAZADA,
                                        'ejecutor_ocupado')
        live = self.orquestador.supervisor.estado_actual()
        preparado = preparar_maniobra(resultado, live, evidencia, ahora_s=ahora_s)
        if not preparado.preparada:
            return preparado
        orden = preparado.orden
        # Guardar un snapshot independiente: Mapping en el contrato puede mutarse.
        evidencia_estable = _copiar_evidencia(orden.evidencia)
        self._orden = replace(orden, evidencia=evidencia_estable)
        self._firma_preparada = _firma_decision(evidencia_estable)
        self._ultimo_evento_s = float(ahora_s)
        self._eventos_controlador = []
        self._inicio_recibido = False
        self.estado = EstadoEjecutor.PREPARADO
        return ResultadoPreparacion(EstadoPreparacion.PREPARADA,
                                    preparado.motivo, self._orden)

    def _fallar(self, causa: str, ahora_s: float, detalle: str,
                estado: EstadoEjecutor = EstadoEjecutor.BLOQUEADO) -> ResultadoEjecucion:
        orden = self._orden
        resultado = None
        if orden is not None and self.orquestador.supervisor.estado == 'en_curso':
            resultado = self.orquestador.fallar(orden.id_maniobra, causa,
                                                tiempo_s=ahora_s)
        self.estado = estado
        return ResultadoEjecucion(estado, None if orden is None else orden.id_maniobra,
                                  detalle, resultado)

    def _vigencia_reserva(self, orden: OrdenManiobra, ahora_s: float) -> bool:
        live = self.orquestador.supervisor.estado_actual()
        return (live.estado == 'en_curso' and live.accion == 'esperar'
                and live.id_maniobra == orden.id_maniobra
                and live.inicio_monotonico_s == orden.reserva.inicio_monotonico_s
                and live.limite_s == orden.reserva.limite_s
                and ahora_s < orden.vence_s)

    def ejecutar(self, evidencia_actual: EvidenciaPreparacion, *,
                 ahora_s: float) -> ResultadoEjecucion:
        orden = self._orden
        if self.estado is not EstadoEjecutor.PREPARADO or orden is None:
            return ResultadoEjecucion(self.estado, None, 'no_hay_orden_preparada')
        if (isinstance(ahora_s, bool) or not isinstance(ahora_s, (int, float))
                or not math.isfinite(ahora_s) or ahora_s < self._ultimo_evento_s):
            return self._fallar('datos_invalidos', self._ultimo_evento_s,
                                'reloj_invalido_o_fuera_de_orden')
        # La verificación puede expirar y bloquear la reserva; sincronizar DFS.
        try:
            verificado = self.orquestador.verificar_tiempo(orden.id_maniobra,
                                                            tiempo_s=ahora_s)
        except (ValueError, RuntimeError):
            return self._fallar('datos_invalidos', ahora_s,
                                'supervisor_no_admite_la_maniobra')
        if verificado.estado != 'en_curso' or not self._vigencia_reserva(orden, ahora_s):
            self.estado = EstadoEjecutor.BLOQUEADO
            return ResultadoEjecucion(self.estado, orden.id_maniobra,
                                      'reserva_expirada_o_no_vigente', verificado)
        if not isinstance(evidencia_actual, EvidenciaPreparacion):
            return self._fallar('datos_invalidos', ahora_s, 'evidencia_actual_ausente')
        try:
            snapshot_estable = _firma_decision(orden.evidencia) == self._firma_preparada
            pose_valida = (evidencia_actual.pose_vigente is True
                           and evidencia_actual.scan_vigente is True
                           and evidencia_actual.geometria_valida is True
                           and evidencia_actual.robot_detenido is True
                           and evidencia_actual.maniobra_incompatible_activa is False
                           and math.isfinite(evidencia_actual.instante_pose_s)
                           and evidencia_actual.instante_pose_s <= ahora_s)
        except (AttributeError, TypeError, ValueError, OverflowError):
            snapshot_estable, pose_valida = False, False
        if (not snapshot_estable or not pose_valida or not _evidencia_decision_compatible(
                orden.evidencia, evidencia_actual, orden)):
            return self._fallar('datos_invalidos', ahora_s,
                                'evidencia_cambio_o_perdio_vigencia')
        # Nunca se confía en el Dictamen guardado en OrdenManiobra.
        live = self.orquestador.supervisor.estado_actual()
        if live.estado != 'en_curso' or live.id_maniobra != orden.id_maniobra:
            return self._fallar('datos_invalidos', ahora_s,
                                'reserva_cambio_antes_de_iniciar')
        self.estado = EstadoEjecutor.EJECUTANDO
        try:
            eventos = tuple(self.adaptador.iniciar(orden, ahora_s))
        except (ValueError, RuntimeError, TypeError) as exc:
            return self._fallar('fallo_controlador', ahora_s,
                                f'adaptador_no_pudo_iniciar: {exc}')
        return self.procesar_eventos(eventos)

    def cancelar(self, *, ahora_s: float) -> ResultadoEjecucion:
        """Bloquea conservadoramente la transacción ante una cancelación solicitada."""
        orden = self._orden
        if orden is None or self.estado not in (EstadoEjecutor.PREPARADO,
                                                 EstadoEjecutor.EJECUTANDO,
                                                 EstadoEjecutor.VALIDANDO_LLEGADA):
            return ResultadoEjecucion(self.estado, None, 'no_hay_maniobra_cancelable')
        if (isinstance(ahora_s, bool) or not isinstance(ahora_s, (int, float))
                or not math.isfinite(ahora_s) or ahora_s < self._ultimo_evento_s):
            return self._fallar('datos_invalidos', self._ultimo_evento_s,
                                'reloj_invalido_durante_cancelacion')
        if self.estado is EstadoEjecutor.PREPARADO:
            # Aun sin despacho, el contrato de reserva no expone liberación
            # coordinada supervisor/DFS; se bloquea para evitar reutilizarla.
            return self._fallar('aproximacion_interrumpida', ahora_s,
                                'cancelada_antes_del_despacho', EstadoEjecutor.CANCELADO)
        metodo = getattr(self.adaptador, 'cancelar', None)
        if not callable(metodo):
            return self._fallar('aproximacion_interrumpida', ahora_s,
                                'adaptador_sin_interfaz_de_cancelacion',
                                EstadoEjecutor.CANCELADO)
        try:
            evento = metodo(orden, ahora_s)
        except (ValueError, RuntimeError, TypeError) as exc:
            return self._fallar('aproximacion_interrumpida', ahora_s,
                                f'cancelacion_rechazada_por_adaptador: {exc}',
                                EstadoEjecutor.CANCELADO)
        return self.procesar_eventos((evento,))

    def procesar_eventos(self, eventos) -> ResultadoEjecucion:
        orden = self._orden
        if orden is None or self.estado not in (EstadoEjecutor.EJECUTANDO,
                                                 EstadoEjecutor.VALIDANDO_LLEGADA):
            return ResultadoEjecucion(self.estado, None, 'evento_sin_ejecucion_activa')
        ultimo_resultado = None
        for evento in eventos:
            if not isinstance(evento, EventoAdaptador):
                return self._fallar('datos_invalidos', max(self._ultimo_evento_s, 0.0),
                                    'tipo_de_evento_incompatible')
            tiempo_valido = (isinstance(evento.instante_s, (int, float))
                             and not isinstance(evento.instante_s, bool)
                             and math.isfinite(evento.instante_s))
            if (evento.id_maniobra != orden.id_maniobra or not tiempo_valido
                    or (self.exigir_sesion_eventos
                        and evento.session_id != orden.sesion_odom)
                    or (evento.session_id is not None
                        and evento.session_id != orden.sesion_odom)
                    or evento.instante_s < self._ultimo_evento_s):
                tiempo_fallo = (max(evento.instante_s, self._ultimo_evento_s)
                                if tiempo_valido else self._ultimo_evento_s)
                return self._fallar('datos_invalidos', tiempo_fallo,
                                    'evento_incompatible_o_fuera_de_orden')
            self._ultimo_evento_s = evento.instante_s
            if evento.tipo is TipoEventoAdaptador.FALLIDA:
                return self._fallar('fallo_controlador', evento.instante_s,
                                    evento.detalle or 'adaptador_informo_fallo')
            if evento.tipo is TipoEventoAdaptador.CANCELADA:
                return self._fallar('aproximacion_interrumpida', evento.instante_s,
                                    evento.detalle or 'maniobra_cancelada',
                                    EstadoEjecutor.CANCELADO)
            if evento.tipo is TipoEventoAdaptador.INICIADA:
                if (self.estado is not EstadoEjecutor.EJECUTANDO
                        or self._inicio_recibido):
                    return self._fallar('datos_invalidos', evento.instante_s,
                                        'inicio_duplicado_o_incompatible')
                self._inicio_recibido = True
                self._eventos_controlador.append(evento)
            elif evento.tipo in (TipoEventoAdaptador.GIRO_COMPLETADO,
                                  TipoEventoAdaptador.TRAMO_COMPLETADO):
                if not self._inicio_recibido:
                    return self._fallar('datos_invalidos', evento.instante_s,
                                        'evento_parcial_antes_del_inicio')
                nombre = ('giro_completado' if evento.tipo is TipoEventoAdaptador.GIRO_COMPLETADO
                          else 'tramo_completado')
                try:
                    ultimo_resultado = self.orquestador.evento_parcial(
                        orden.id_maniobra, nombre, tiempo_s=evento.instante_s)
                except (ValueError, RuntimeError) as exc:
                    return self._fallar('datos_invalidos', evento.instante_s,
                                        f'evento_parcial_rechazado: {exc}')
            elif evento.tipo is TipoEventoAdaptador.ESTADO:
                if (not self._inicio_recibido
                        or evento.estado_controlador not in ValidadorLlegada.SECUENCIA):
                    return self._fallar('datos_invalidos', evento.instante_s,
                                        'estado_controlador_incompatible')
                self._eventos_controlador.append(evento)
            elif evento.tipo is TipoEventoAdaptador.COMPLETADA:
                if (not self._inicio_recibido or evento.llegada is None
                        or evento.estado_controlador != 'PARADA_CENTRO'):
                    return self._fallar('datos_invalidos', evento.instante_s,
                                        'completada_sin_evidencia_de_llegada')
                self._eventos_controlador.append(evento)
                self.estado = EstadoEjecutor.VALIDANDO_LLEGADA
                return self._validar_y_confirmar(evento, evento.llegada)
            else:
                return self._fallar('datos_invalidos', evento.instante_s,
                                    'tipo_de_evento_desconocido')
        return ResultadoEjecucion(self.estado, orden.id_maniobra,
                                  'esperando_eventos_de_llegada', ultimo_resultado)

    def _validar_y_confirmar(self, evento: EventoAdaptador,
                             llegada: DatosLlegada) -> ResultadoEjecucion:
        orden = self._orden
        if orden is None:
            return ResultadoEjecucion(EstadoEjecutor.BLOQUEADO, None,
                                      'orden_ausente_durante_validacion')
        live = self.orquestador.supervisor.estado_actual()
        if live.estado != 'en_curso' or live.id_maniobra != orden.id_maniobra:
            return self._fallar('datos_invalidos', evento.instante_s,
                                'reserva_no_vigente_antes_de_confirmar')
        try:
            plazo = self.orquestador.verificar_tiempo(orden.id_maniobra,
                                                       tiempo_s=evento.instante_s)
        except (ValueError, RuntimeError) as exc:
            return self._fallar('datos_invalidos', evento.instante_s,
                                f'no_se_pudo_verificar_reserva: {exc}')
        live = self.orquestador.supervisor.estado_actual()
        if plazo.estado != 'en_curso' or live.estado != 'en_curso':
            self.estado = EstadoEjecutor.BLOQUEADO
            return ResultadoEjecucion(self.estado, orden.id_maniobra,
                                      'reserva_expirada_antes_de_confirmar', plazo)
        try:
            terminal = llegada.validacion_terminal
            if terminal is not None:
                if (not isinstance(terminal, ResultadoCallejon)
                        or terminal.estado is not EstadoCallejon.VALIDADO
                        or terminal.confirmable_dfs is not True
                        or terminal.sesion_id != orden.sesion_odom
                        or terminal.maniobra_id != orden.id_maniobra
                        or terminal.inicio_reserva_s != orden.reserva.inicio_monotonico_s
                        or terminal.limite_reserva_s != orden.reserva.limite_s
                        or llegada.sesion_id != orden.sesion_odom
                        or terminal.salidas != llegada.salidas
                        or terminal.salida_regreso != llegada.salida_regreso):
                    raise ValueError('validacion_terminal_no_autorizable_o_incompatible')
                estado_validacion = 'reposo_validado'
            else:
                validador = ValidadorLlegada(orden.id_maniobra)
                for recibido in self._eventos_controlador:
                    tipo = recibido.tipo.value
                    if recibido.tipo not in (TipoEventoAdaptador.INICIADA,
                                             TipoEventoAdaptador.ESTADO,
                                             TipoEventoAdaptador.COMPLETADA,
                                             TipoEventoAdaptador.FALLIDA):
                        continue
                    payload = {'id_maniobra': orden.id_maniobra, 'evento': tipo,
                               'instante_monotonico': recibido.instante_s}
                    if recibido.estado_controlador is not None:
                        payload['estado_controlador'] = recibido.estado_controlador
                    validador.registrar_evento(json.dumps(payload), recibido.instante_s)
                for scan_s in llegada.scans_s:
                    validador.registrar_scan(scan_s)
                for pose in llegada.poses_reposo:
                    validador.registrar_odom(pose)
            # The timer may already have advanced the supervisor clock after
            # the last sensor sample. Keep validation monotonic while the
            # validators independently enforce sample freshness.
            tiempo_validacion = max(
                evento.instante_s,
                max((p.recibido_s for p in llegada.poses_reposo),
                    default=evento.instante_s))
            if any(not math.isfinite(scan) or scan > tiempo_validacion
                   for scan in llegada.scans_s):
                raise ValueError('scan_futuro_o_tiempo_invalido')
            if terminal is None:
                estado_validacion = validador.resultado(tiempo_validacion)['estado']
        except (ValueError, TypeError, AttributeError) as exc:
            return self._fallar('datos_invalidos', evento.instante_s,
                                f'evidencia_llegada_invalida: {exc}')
        if (estado_validacion != 'reposo_validado'
                or llegada.controlador_confirma_llegada is not True
                or llegada.robot_detenido_confirmado is not True):
            return self._fallar('datos_invalidos', evento.instante_s,
                                'validacion_independiente_de_llegada_rechazada')
        pose_final = llegada.poses_reposo[-1]
        error_centro = math.hypot(pose_final.x - llegada.centro.x,
                                  pose_final.y - llegada.centro.y)
        error_yaw = abs(math.atan2(
            math.sin(pose_final.yaw - llegada.geometria.yaw),
            math.cos(pose_final.yaw - llegada.geometria.yaw)))
        tolerancia_yaw = math.radians(
            self.orquestador.reconocedor.tolerancia_angular_grados)
        if (error_centro > self.orquestador.reconocedor.radio_m
                or error_yaw > tolerancia_yaw):
            return self._fallar('datos_invalidos', evento.instante_s,
                                'pose_final_no_coincide_con_centro_o_geometria')
        try:
            plazo_final = self.orquestador.verificar_tiempo(
                orden.id_maniobra, tiempo_s=tiempo_validacion)
        except (ValueError, RuntimeError) as exc:
            return self._fallar('datos_invalidos', tiempo_validacion,
                                f'reserva_invalida_al_validar_reposo: {exc}')
        live = self.orquestador.supervisor.estado_actual()
        if plazo_final.estado != 'en_curso' or live.estado != 'en_curso':
            self.estado = EstadoEjecutor.BLOQUEADO
            return ResultadoEjecucion(self.estado, orden.id_maniobra,
                                      'reserva_expirada_antes_de_confirmar', plazo_final)
        if live.estado != 'en_curso' or live.id_maniobra != orden.id_maniobra:
            return self._fallar('datos_invalidos', tiempo_validacion,
                                'supervisor_cambio_antes_de_confirmar')
        try:
            resultado = self.orquestador.confirmar_llegada(
                orden.id_maniobra, llegada.id_nodo, llegada.salidas,
                llegada.salida_regreso, llegada.centro, llegada.geometria,
                tiempo_s=tiempo_validacion,
                controlador_confirma_llegada=True,
                robot_detenido_confirmado=True)
        except (ValueError, RuntimeError, TypeError) as exc:
            return self._fallar('datos_invalidos', tiempo_validacion,
                                f'orquestador_rechazo_llegada: {exc}')
        if resultado.estado != 'llegada_registrada':
            self.estado = EstadoEjecutor.BLOQUEADO
            return ResultadoEjecucion(self.estado, orden.id_maniobra,
                                      'orquestador_no_registro_llegada', resultado)
        self.estado = EstadoEjecutor.CONFIRMADO
        self._orden = None
        self._firma_preparada = None
        return ResultadoEjecucion(self.estado, orden.id_maniobra,
                                  'llegada_validada_y_confirmada', resultado)
