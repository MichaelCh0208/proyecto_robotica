"""Validación independiente y ROS-free de un extremo terminal DFS.

La geometría se evalúa con el modelo visible ya usado por
monitor_cierre_geometrico_n0_dfs; no interpreta la falta de apertura detectada
como pared cerrada. El resultado sintético nunca es confirmable para DFS.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Optional

try:
    from .gestion_fallos import Dictamen
    from .monitor_cierre_geometrico_n0_dfs import diagnosticar
    from .seguimiento_pasillo_core import (
        MAX_AVANCE, MAX_DESVIACION_RUMBO, MAX_DERIVA_LATERAL,
        MAX_EDAD, UMBRAL_PERMANENCIA, UMBRAL_REPOSO_V, UMBRAL_REPOSO_W,
        desplazamiento_local, normalizar,
    )
    from .validacion_llegada_ros import PoseReposo
except ImportError:
    from gestion_fallos import Dictamen
    from monitor_cierre_geometrico_n0_dfs import diagnosticar
    from seguimiento_pasillo_core import (
        MAX_AVANCE, MAX_DESVIACION_RUMBO, MAX_DERIVA_LATERAL,
        MAX_EDAD, UMBRAL_PERMANENCIA, UMBRAL_REPOSO_V, UMBRAL_REPOSO_W,
        desplazamiento_local, normalizar,
    )
    from validacion_llegada_ros import PoseReposo


class FuenteEvidencia(str, Enum):
    ROS_ACTUAL = 'ros_actual'
    SINTETICA = 'sintetica'


class EstadoCallejon(str, Enum):
    VALIDADO = 'callejon_terminal_validado'
    APERTURA_LATERAL = 'salida_lateral_transitable'
    INDETERMINADO = 'geometria_indeterminada'
    IDENTIDAD_INCOMPATIBLE = 'identidad_incompatible'
    RESERVA_EXPIRADA = 'reserva_expirada'
    MOVIMIENTO_INCOMPATIBLE = 'pose_o_reposo_incompatibles'
    FUENTE_NO_REAL = 'evidencia_no_fisica'


@dataclass(frozen=True)
class MuestraTerminal:
    sesion_id: str
    scan: object
    recibido_scan_s: float
    pose: PoseReposo


@dataclass(frozen=True)
class EvidenciaCallejon:
    sesion_id: str
    maniobra_id: str
    estado_seguimiento: str
    fuente: FuenteEvidencia
    instante_terminal_s: float
    ahora_s: float
    reserva_actual: Dictamen
    inicio_reserva_s: float
    limite_reserva_s: float
    pose_inicio: PoseReposo
    frente_inicio_m: Optional[float]
    muestras: tuple[MuestraTerminal, ...]
    frente_inicio_sin_retorno: bool = False


@dataclass(frozen=True)
class ResultadoCallejon:
    estado: EstadoCallejon
    motivo: str
    salidas: tuple[str, ...] = ()
    salida_regreso: Optional[str] = None
    centro_xy: Optional[tuple[float, float]] = None
    rumbo_rad: Optional[float] = None
    diagnosticos: tuple[dict, ...] = ()
    confirmable_dfs: bool = False
    sesion_id: Optional[str] = None
    maniobra_id: Optional[str] = None
    inicio_reserva_s: Optional[float] = None
    limite_reserva_s: Optional[float] = None


def _resultado(estado, motivo, diagnosticos=()):
    return ResultadoCallejon(estado, motivo, diagnosticos=tuple(diagnosticos))


def validar_callejon_terminal(e: EvidenciaCallejon, *,
                               sesion_actual: str,
                               maniobra_activa_id: str) -> ResultadoCallejon:
    """Clasifica el extremo solo con evidencias actuales, redundantes y coherentes.

    Umbrales geométricos y de reposo provienen del monitor 14.8 y del motor
    14.3B existentes. No crea ni modifica criterios operativos.
    """
    if not isinstance(e, EvidenciaCallejon):
        return _resultado(EstadoCallejon.INDETERMINADO, 'evidencia_terminal_invalida')
    if (e.sesion_id != sesion_actual or e.maniobra_id != maniobra_activa_id
            or e.reserva_actual.id_maniobra != maniobra_activa_id
            or e.reserva_actual.estado != 'en_curso'
            or e.reserva_actual.accion != 'esperar'
            or e.reserva_actual.inicio_monotonico_s != e.inicio_reserva_s
            or e.reserva_actual.limite_s != e.limite_reserva_s):
        return _resultado(EstadoCallejon.IDENTIDAD_INCOMPATIBLE,
                          'sesion_maniobra_o_reserva_no_coincide')
    tiempos = (e.ahora_s, e.instante_terminal_s, e.inicio_reserva_s,
               e.limite_reserva_s)
    if (any(isinstance(t, bool) or not isinstance(t, (int, float)) or not math.isfinite(t)
            for t in tiempos) or e.limite_reserva_s <= 0
            or e.ahora_s < e.inicio_reserva_s
            or e.ahora_s >= e.inicio_reserva_s + e.limite_reserva_s):
        return _resultado(EstadoCallejon.RESERVA_EXPIRADA,
                          'reserva_o_reloj_fuera_de_vigencia')
    frente_valido = (
        e.frente_inicio_sin_retorno is True and e.frente_inicio_m is None
    ) or (
        e.frente_inicio_sin_retorno is False
        and isinstance(e.frente_inicio_m, (int, float))
        and not isinstance(e.frente_inicio_m, bool)
        and math.isfinite(e.frente_inicio_m)
        and e.frente_inicio_m > UMBRAL_PERMANENCIA
    )
    if (e.estado_seguimiento != 'cierre_frontal_candidato'
            or not frente_valido):
        return _resultado(EstadoCallejon.INDETERMINADO,
                          'no_hay_transicion_de_pasillo_a_cierre_terminal')
    if len(e.muestras) < 5:
        return _resultado(EstadoCallejon.INDETERMINADO,
                          'se_requieren_cinco_muestras_terminales')
    muestras = e.muestras[-5:]
    tiempos_scan = [m.recibido_scan_s for m in muestras]
    tiempos_odom = [m.pose.recibido_s for m in muestras]
    if (any(m.sesion_id != sesion_actual for m in muestras)
            or any(not math.isfinite(t) for t in tiempos_scan + tiempos_odom)
            or any(b <= a for a, b in zip(tiempos_scan, tiempos_scan[1:]))
            or any(b <= a for a, b in zip(tiempos_odom, tiempos_odom[1:]))
            or any(t > e.ahora_s or t < e.inicio_reserva_s
                   for t in tiempos_scan + tiempos_odom)
            or e.ahora_s - tiempos_scan[-1] > MAX_EDAD
            or e.ahora_s - tiempos_odom[-1] > MAX_EDAD
            or any(abs(a-b) > MAX_EDAD for a, b in zip(tiempos_scan, tiempos_odom))):
        return _resultado(EstadoCallejon.INDETERMINADO,
                          'sensores_obsoletos_desordenados_o_de_otra_sesion')
    if (not math.isfinite(e.pose_inicio.x) or not math.isfinite(e.pose_inicio.y)
            or not math.isfinite(e.pose_inicio.yaw)):
        return _resultado(EstadoCallejon.MOVIMIENTO_INCOMPATIBLE,
                          'pose_inicio_no_finita')
    inicio = (e.pose_inicio.x, e.pose_inicio.y, e.pose_inicio.yaw)
    poses = [m.pose for m in muestras]
    for pose in poses:
        avance, deriva = desplazamiento_local(inicio[:2], (pose.x, pose.y), inicio[2])
        if (avance <= 0.0 or avance > MAX_AVANCE
                or abs(deriva) > MAX_DERIVA_LATERAL
                or abs(normalizar(pose.yaw - inicio[2])) > MAX_DESVIACION_RUMBO):
            return _resultado(EstadoCallejon.MOVIMIENTO_INCOMPATIBLE,
                              'avance_deriva_o_rumbo_fuera_de_criterio_existente')
        if abs(pose.v) > UMBRAL_REPOSO_V or abs(pose.omega) > UMBRAL_REPOSO_W:
            return _resultado(EstadoCallejon.MOVIMIENTO_INCOMPATIBLE,
                              'robot_no_confirmado_en_reposo')
    pose_final = poses[-1]
    if any(math.hypot(p.x - pose_final.x, p.y - pose_final.y) > .01 for p in poses):
        return _resultado(EstadoCallejon.MOVIMIENTO_INCOMPATIBLE,
                          'deriva_durante_ventana_de_reposo')

    diagn = tuple(diagnosticar(m.scan) for m in muestras)
    for d in diagn:
        if d.get('razon') == 'indicio_de_discontinuidad':
            lados = d.get('lados', {})
            con_apertura = tuple(l for l in ('izquierda', 'derecha')
                                  if lados.get(l, {}).get('abertura_candidata', 0) > 0)
            if con_apertura:
                return _resultado(EstadoCallejon.APERTURA_LATERAL,
                                  'apertura_detectada_en_' + '_'.join(con_apertura), diagn)
        if not d.get('valido'):
            return _resultado(EstadoCallejon.INDETERMINADO,
                              'cobertura_geometrica_lateral_insuficiente_o_no_cerrada', diagn)
    if any(d.get('frente_m') is None or d['frente_m'] > UMBRAL_PERMANENCIA for d in diagn):
        return _resultado(EstadoCallejon.INDETERMINADO,
                          'cierre_frontal_no_persistente', diagn)
    real = e.fuente is FuenteEvidencia.ROS_ACTUAL
    return ResultadoCallejon(
        EstadoCallejon.VALIDADO,
        ('cierre_frontal_y_ambos_sectores_laterales_compatibles_en_cinco_muestras'
         if real else 'clasificacion_sintetica_sin_autorizacion_dfs'),
        salidas=('atras',), salida_regreso='atras',
        centro_xy=(pose_final.x, pose_final.y), rumbo_rad=pose_final.yaw,
        diagnosticos=diagn, confirmable_dfs=real, sesion_id=e.sesion_id,
        maniobra_id=e.maniobra_id, inicio_reserva_s=e.inicio_reserva_s,
        limite_reserva_s=e.limite_reserva_s)
