"""Adaptador ROS-facing sin publicador; el nodo coordinador posee /cmd_vel."""
from __future__ import annotations

import math
import sys
from pathlib import Path

try:
    from .adaptadores_maniobra import EventoAdaptador, TipoEventoAdaptador
    from .contrato_maniobras_dfs import ManiobraRelativa, OrdenManiobra
    from .seguimiento_pasillo_core import (
        MAX_AVANCE, MAX_EDAD, MAX_TIEMPO, SeguimientoPasilloCore,
    )
except ImportError:
    from adaptadores_maniobra import EventoAdaptador, TipoEventoAdaptador
    from contrato_maniobras_dfs import ManiobraRelativa, OrdenManiobra
    from seguimiento_pasillo_core import (
        MAX_AVANCE, MAX_EDAD, MAX_TIEMPO, SeguimientoPasilloCore,
    )


def _cargar_geometria_fase4():
    """Carga los estimadores de pared y seguridad ya usados en Fase 4."""
    control = Path(__file__).resolve().parents[1] / 'control'
    if str(control) not in sys.path:
        sys.path.insert(0, str(control))
    from salida_frontal_n0_dfs import evaluar_seguridad, comando_entrada
    from soporte_integracion.recuperacion_pasillo_l_v2 import (
        recta_pared_derecha, recta_pared_izquierda, paredes_compatibles,
    )
    from soporte_integracion.geometria_cruce import frontal
    from aproximacion_cruce_cuatro_direcciones import obstaculo_cercano, wrap
    from geometria_l import velocidad_angular
    return (evaluar_seguridad, comando_entrada, recta_pared_derecha,
            recta_pared_izquierda, paredes_compatibles, frontal,
            obstaculo_cercano, wrap, velocidad_angular)


def _pose_odom(odom):
    p = odom.pose.pose.position
    q = odom.pose.pose.orientation
    n2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
    if not math.isfinite(n2) or not 0.5 < n2 < 1.5:
        raise ValueError('cuaternion_odom_invalido_en_salida_cruce')
    n = math.sqrt(n2)
    x, y, z, w = q.x/n, q.y/n, q.z/n, q.w/n
    yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    return float(p.x), float(p.y), yaw


class _SalidaDesdeCentro:
    """Salida del cruce y recuperación lateral bajo el publicador central.

    Reusa la entrada lenta y sus criterios de pared/reposo de Fase 4.4.
    Fase 4.4 es un Node con publicador propio, así que aquí se adapta su FSM
    como productor de intenciones; la autoridad ROS continúa en el nodo DFS.
    """
    V_ENTRADA = 0.013
    V_RECUP = 0.025
    V_PRECAUCION = 0.013
    MAX_ENTRADA = 0.78
    N_PAREDES = 5
    N_ESTABLES = 5
    AVANCE_POST_PAREDES = 0.15
    REPOSO_S = 0.8
    MAX_DURACION_S = 85.0
    TOL_LATERAL = 0.012
    TOL_ANGULAR = math.radians(2)
    TOL_COHERENCIA = math.radians(5)

    def __init__(self, odom, ancho_m, rumbo_rad, ahora_s, scan_seq):
        self.inicio = _pose_odom(odom)
        self.rumbo = float(rumbo_rad)
        if not math.isfinite(self.rumbo) or not (0.55 <= ancho_m <= 1.0):
            raise ValueError('evidencia_geometrica_de_salida_invalida')
        self.ancho = float(ancho_m)
        self.inicio_s = ahora_s
        self.fase = 'SALIR_CRUCE'
        self.racha_paredes = 0
        self.pares = []
        self.avance_paredes = None
        self.estables = 0
        self.scan_seq = scan_seq
        self.odom_seq = -1
        self.reposos = 0
        self.inicio_reposo_s = None
        self.pausa_s = None
        self.pausa_pose = None
        self.pausa_confirmadas = 0
        self.avance_actual = 0.0
        self.motivo = ''
        self._funciones = None

    def _geometria(self):
        if self._funciones is None:
            self._funciones = _cargar_geometria_fase4()
        return self._funciones

    def _fallar(self, motivo):
        self.fase = 'FALLO'
        self.motivo = motivo
        return (0.0, 0.0), True

    def _lectura_segura(self, scan, pose, ahora_s, recibido_scan_s,
                        recibido_odom_s):
        if (not math.isfinite(ahora_s) or not math.isfinite(recibido_scan_s)
                or not math.isfinite(recibido_odom_s)
                or not 0 <= ahora_s-recibido_scan_s <= MAX_EDAD
                or not 0 <= ahora_s-recibido_odom_s <= MAX_EDAD):
            raise ValueError('sensores_obsoletos_durante_salida_cruce')
        evaluar, _, _, _, _, frontal, obstaculo, _, _ = self._geometria()
        frente, distancia_minima = frontal(scan), obstaculo(scan)
        if distancia_minima is None:
            raise ValueError('barrido_sin_distancia_minima_en_salida_cruce')
        avance, lateral, error = evaluar(
            self.inicio[:2], pose, self.rumbo, frente, distancia_minima,
            max_avance=self.MAX_ENTRADA)
        self.avance_actual = avance
        return avance, lateral, error, frente

    def paso(self, *, scan, odom, scan_seq, odom_seq, tscan, todom, ahora_s):
        if self.fase == 'FALLO':
            return (0.0, 0.0), True
        if ahora_s-self.inicio_s > self.MAX_DURACION_S:
            return self._fallar('plazo_de_salida_y_recuperacion_excedido')
        try:
            pose = _pose_odom(odom)
            avance, lateral, error, _ = self._lectura_segura(
                scan, pose, ahora_s, tscan, todom)
            (_, entrada, derecha, izquierda, compatibles, _, _, wrap,
             velocidad_angular) = self._geometria()
            dr, dl = derecha(scan), izquierda(scan)
            nuevo_scan = scan_seq != self.scan_seq
            if nuevo_scan:
                self.scan_seq = scan_seq

            if self.fase == 'SALIR_CRUCE':
                if nuevo_scan:
                    compatible = compatibles(dr, dl, self.ancho)
                    coherente = (compatible and abs(wrap(pose[2]-dr[1]
                                                          - self.rumbo)) <= self.TOL_COHERENCIA)
                    self.racha_paredes = self.racha_paredes+1 if coherente else 0
                    if self.racha_paredes >= self.N_PAREDES:
                        self.fase = 'RECUPERAR_REFERENCIA'
                        self.avance_paredes = avance
                        self.pares.clear()
                        self.estables = 0
                        return (0.0, 0.0), False
                return entrada(lateral, error), False

            if self.fase == 'PAUSA_REFERENCIA':
                if ahora_s-self.pausa_s > 4.0:
                    return self._fallar('referencias_laterales_no_recuperadas')
                if math.hypot(pose[0]-self.pausa_pose[0],
                              pose[1]-self.pausa_pose[1]) > .025:
                    return self._fallar('deriva_excesiva_durante_pausa_de_referencia')
                if nuevo_scan:
                    compatible = compatibles(dr, dl, self.ancho)
                    coherente = (compatible and abs(wrap(pose[2]-dr[1]
                                                          - self.rumbo)) <= self.TOL_COHERENCIA)
                    self.pausa_confirmadas = self.pausa_confirmadas+1 if coherente else 0
                    if self.pausa_confirmadas >= 3:
                        self.fase = 'RECUPERAR_REFERENCIA'
                        self.pares.clear()
                        self.estables = 0
                return (0.0, 0.0), False

            if self.fase == 'RECUPERAR_REFERENCIA':
                if dr is None:
                    self.fase = 'PAUSA_REFERENCIA'
                    self.pausa_s = ahora_s
                    self.pausa_pose = pose[:2]
                    self.pausa_confirmadas = 0
                    return (0.0, 0.0), False
                compatible = compatibles(dr, dl, self.ancho)
                if nuevo_scan:
                    self.pares.append((dl[0], dr[0]) if compatible else None)
                    self.pares = self.pares[-self.N_PAREDES:]
                parejas = [p for p in self.pares if p is not None]
                if compatible and len(parejas) >= self.N_PAREDES:
                    d_l = sorted(p[0] for p in parejas)[len(parejas)//2]
                    d_r = sorted(p[1] for p in parejas)[len(parejas)//2]
                    ey = (d_l-d_r)/2
                else:
                    ey = self.ancho/2-dr[0]
                et = dr[1]
                discrepancia = abs(wrap(et-error))
                if (abs(ey) > .14 or abs(et) > math.radians(15)
                        or discrepancia > math.radians(10)):
                    return self._fallar('geometria_lateral_u_odom_incompatibles')
                if nuevo_scan:
                    estable = (abs(ey) <= self.TOL_LATERAL
                               and abs(et) <= self.TOL_ANGULAR
                               and discrepancia <= self.TOL_COHERENCIA)
                    self.estables = self.estables+1 if estable else 0
                if (avance-self.avance_paredes >= self.AVANCE_POST_PAREDES
                        and self.estables >= self.N_ESTABLES):
                    self.fase = 'REPOSO_TRANSFERENCIA'
                    self.inicio_reposo_s = ahora_s
                    self.odom_seq = odom_seq
                    self.reposos = 0
                    return (0.0, 0.0), False
                _, w = velocidad_angular(ey, et)
                velocidad = (self.V_RECUP if discrepancia <= self.TOL_COHERENCIA
                             else self.V_PRECAUCION)
                return (velocidad, max(-.20, min(.20, w))), False

            if self.fase == 'REPOSO_TRANSFERENCIA':
                if odom_seq != self.odom_seq:
                    self.odom_seq = odom_seq
                    tw = odom.twist.twist
                    self.reposos = (self.reposos+1 if abs(tw.linear.x) <= .005
                                    and abs(tw.angular.z) <= .02 else 0)
                if (ahora_s-self.inicio_reposo_s >= self.REPOSO_S
                        and self.reposos >= self.N_ESTABLES):
                    self.fase = 'SEGUIR_PASILLO'
                    return (0.0, 0.0), False
                return (0.0, 0.0), False
        except (ValueError, TypeError, AttributeError, OverflowError) as exc:
            return self._fallar(f'{type(exc).__name__}:{exc}')
        return (0.0, 0.0), False


class AdaptadorROSSeguimientoFrontal:
    """Composición del controlador existente con sensores y autoridad externa."""
    def __init__(self, *, session_id: str, estimador, autoridad_cmd_vel,
                 ancho_pasillo_m: float = 0.80,
                 log=None, reloj=None):
        if not session_id or not session_id.strip():
            raise ValueError('session_id requerido')
        self.session_id = session_id
        self.ancho_pasillo_m = ancho_pasillo_m
        self.core = SeguimientoPasilloCore(
            mover=True, validar_cierre_reposo=False,
            max_segundos=MAX_TIEMPO, max_avance=MAX_AVANCE,
            estimador=estimador,
            publicador_externo=autoridad_cmd_vel,
            log=log,
            **({'reloj': reloj} if reloj is not None else {}),
        )
        self.id_maniobra = None
        self._start_time = None
        self._started = False
        self._last_reported_state = None
        self._reported_failure = False
        self._salida = None
        self._pasillo_activo = False

    def recibir_scan(self, scan, recibido_s: float):
        self.core.recibir_scan(scan, recibido_s)

    def recibir_odom(self, odom, recibido_s: float):
        self.core.recibir_odom(odom, recibido_s)

    def iniciar(self, orden: OrdenManiobra, ahora_s: float):
        if self._started:
            raise RuntimeError('El adaptador solo admite una maniobra por sesión')
        if (orden.nodo_origen != 'N0' or orden.salida_dfs != 'frente'
                or orden.propuesta.tipo != 'explorar'
                or orden.maniobra_relativa is not ManiobraRelativa.FRENTE):
            raise ValueError('Solo se admite la primera exploración frontal desde N0')
        self.id_maniobra = orden.id_maniobra
        self._start_time = ahora_s
        self._started = True
        self._salida = _SalidaDesdeCentro(
            self.core.odom, self.ancho_pasillo_m,
            orden.rumbo_objetivo_rad, ahora_s, self.core.seq_scan)
        return (EventoAdaptador(orden.id_maniobra, TipoEventoAdaptador.INICIADA,
                                ahora_s, 'SEGUIR_PASILLO', session_id=self.session_id),)

    def paso(self, ahora_s: float):
        """Avanza la FSM por timer y devuelve intención de velocidad/terminal."""
        if not self._started or self.core.finalizado:
            return self.core.last_cmd, self.core.finalizado
        if not self._pasillo_activo:
            if self._salida is None:
                self._reported_failure = True
                self.core.detener('fallo_seguridad',
                                  'salida_desde_cruce_no_inicializada')
                self.core.finalizado = True
                return self.core.last_cmd, True
            comando, _ = self._salida.paso(
                scan=self.core.scan, odom=self.core.odom,
                scan_seq=self.core.seq_scan, odom_seq=self.core.seq_odom,
                tscan=self.core.tscan, todom=self.core.todom, ahora_s=ahora_s)
            self.core.comando(*comando)
            self.core.estado = self._salida.fase
            self.core.motivo = self._salida.motivo
            if self._salida.fase == 'FALLO':
                self._reported_failure = True
                self.core.finalizado = True
            elif self._salida.fase == 'SEGUIR_PASILLO':
                try:
                    self.core.p0 = _pose_odom(self.core.odom)
                    self.core.max_avance = MAX_AVANCE-self._salida.avance_actual
                    if self.core.max_avance <= 0:
                        raise ValueError(
                            'sin_presupuesto_de_avance_para_seguimiento')
                    self.core.procesado = self.core.seq_scan-1
                    self.core.estado = 'ESPERA_SENSORES'
                    self._pasillo_activo = True
                except (ValueError, TypeError, AttributeError,
                        OverflowError) as exc:
                    self._reported_failure = True
                    self.core.detener('fallo_seguridad', str(exc))
                    self.core.finalizado = True
            return self.core.last_cmd, self.core.finalizado
        self.core.paso(ahora_s)
        if self.core.finalizado and self.core.estado != 'cierre_frontal_candidato':
            self._reported_failure = True
        return self.core.last_cmd, self.core.finalizado

    @property
    def terminal(self) -> bool:
        return (self._started and self._pasillo_activo and self.core.finalizado
                and self.core.estado == 'cierre_frontal_candidato')

    @property
    def fracaso(self) -> bool:
        return self._reported_failure

    def evento_fallido(self, ahora_s: float, detalle: str):
        if self.id_maniobra is None:
            raise RuntimeError('No hay maniobra iniciada')
        return EventoAdaptador(self.id_maniobra, TipoEventoAdaptador.FALLIDA,
                               ahora_s, self.core.estado, detalle,
                               session_id=self.session_id)

    def evento_completado(self, llegada, ahora_s: float):
        if self.id_maniobra is None:
            raise RuntimeError('No hay maniobra iniciada')
        return EventoAdaptador(self.id_maniobra, TipoEventoAdaptador.COMPLETADA,
                               ahora_s, 'PARADA_CENTRO', llegada=llegada,
                               session_id=self.session_id)

    def cancelar(self, orden: OrdenManiobra, ahora_s: float):
        if self.id_maniobra != orden.id_maniobra:
            raise ValueError('Cancelación de otra maniobra')
        self.core.detener('fallo_seguridad', 'Cancelacion solicitada por el coordinador')
        self.core.finalizado = True
        return EventoAdaptador(orden.id_maniobra, TipoEventoAdaptador.CANCELADA,
                               ahora_s, self.core.estado, 'cancelada',
                               session_id=self.session_id)

    def parada_emergencia(self, ahora_s: float, motivo: str):
        if self._salida is not None:
            self._salida.fase = 'FALLO'
            self._salida.motivo = motivo
        self.core.detener('fallo_seguridad', motivo)
        self.core.finalizado = True
        return self.evento_fallido(ahora_s, motivo)
