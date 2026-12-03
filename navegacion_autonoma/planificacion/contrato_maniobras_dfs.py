"""Preparación lógica de órdenes DFS, sin ROS ni autorización de movimiento.

Las etiquetas de salida DFS son opacas. El adaptador entrega el rumbo odométrico
validado de cada salida; aquí se deriva únicamente la maniobra relativa.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Mapping, Optional

try:
    from .confirmacion_geometrica import DIRECCIONES
    from .dfs_transaccional import Propuesta
    from .gestion_fallos import Dictamen
    from .orquestador_dfs import ResultadoOrquestacion
except ImportError:
    from confirmacion_geometrica import DIRECCIONES
    from dfs_transaccional import Propuesta
    from gestion_fallos import Dictamen
    from orquestador_dfs import ResultadoOrquestacion


# La misma tolerancia angular que usa el reconocedor geométrico existente.
TOLERANCIA_ANGULAR_GRADOS = 12.0


class ManiobraRelativa(str, Enum):
    FRENTE = 'frente'
    IZQUIERDA = 'izquierda'
    DERECHA = 'derecha'
    RETORNO = 'retorno'


class EstadoPreparacion(str, Enum):
    PREPARADA = 'preparada'
    RECHAZADA = 'rechazada'


@dataclass(frozen=True)
class EvidenciaPreparacion:
    sesion_odom: str
    nodo_actual: str
    salidas_disponibles: tuple[str, ...]
    rumbo_actual_rad: float
    rumbos_salidas_rad: Mapping[str, float]
    instante_pose_s: float
    pose_vigente: bool
    scan_vigente: bool
    geometria_valida: bool
    robot_detenido: bool
    maniobra_incompatible_activa: bool = False


@dataclass(frozen=True)
class OrdenManiobra:
    propuesta: Propuesta
    reserva: Dictamen
    sesion_odom: str
    rumbo_actual_rad: float
    rumbo_objetivo_rad: float
    giro_relativo_rad: float
    maniobra_relativa: ManiobraRelativa
    preparada_s: float
    vence_s: float
    evidencia: EvidenciaPreparacion

    @property
    def id_maniobra(self) -> str:
        return self.propuesta.id_maniobra

    @property
    def nodo_origen(self) -> str:
        return self.propuesta.origen

    @property
    def salida_dfs(self) -> str:
        return self.propuesta.salida

    @property
    def autoriza_movimiento(self) -> bool:
        return False


@dataclass(frozen=True)
class ResultadoPreparacion:
    estado: EstadoPreparacion
    motivo: str
    orden: Optional[OrdenManiobra] = None

    @property
    def preparada(self) -> bool:
        return self.estado is EstadoPreparacion.PREPARADA

    @property
    def autoriza_movimiento(self) -> bool:
        return False


def _finito(valor: float, nombre: str) -> float:
    if isinstance(valor, bool) or not isinstance(valor, (int, float)):
        raise ValueError(f'{nombre} debe ser un número finito')
    try:
        convertido = float(valor)
    except (OverflowError, ValueError):
        raise ValueError(f'{nombre} debe ser un número finito') from None
    if not math.isfinite(convertido):
        raise ValueError(f'{nombre} debe ser un número finito')
    return convertido


def normalizar_angulo(theta: float) -> float:
    """Normaliza a [-pi, pi] con +yaw como giro a la izquierda en ROS."""
    theta = _finito(theta, 'angulo')
    return math.atan2(math.sin(theta), math.cos(theta))


def traducir_orientaciones(rumbo_actual_rad: float,
                           rumbo_objetivo_rad: float) -> tuple[float, ManiobraRelativa]:
    """Traduce dos rumbos a frente/izquierda/derecha/retorno.

    Se rechazan diferencias que no coinciden con un múltiplo de 90 grados
    dentro de la tolerancia angular ya usada por la asociación geométrica.
    """
    actual = _finito(rumbo_actual_rad, 'rumbo_actual_rad')
    objetivo = _finito(rumbo_objetivo_rad, 'rumbo_objetivo_rad')
    delta = normalizar_angulo(objetivo - actual)
    opciones = (
        (0.0, ManiobraRelativa.FRENTE),
        (math.pi / 2.0, ManiobraRelativa.IZQUIERDA),
        (-math.pi / 2.0, ManiobraRelativa.DERECHA),
        (math.pi, ManiobraRelativa.RETORNO),
    )
    error, accion = min(
        ((abs(normalizar_angulo(delta - angulo)), accion)
         for angulo, accion in opciones), key=lambda par: par[0]
    )
    if error > math.radians(TOLERANCIA_ANGULAR_GRADOS):
        raise ValueError('orientacion_ambigua')
    return delta, accion


def rumbos_desde_salidas_relativas(rumbo_actual_rad: float,
                                   salidas: tuple[str, ...]) -> dict[str, float]:
    """Proyecta las etiquetas relativas canónicas a rumbos odométricos.

    Salidas DFS con cualquier otra etiqueta deben llegar con rumbos explícitos
    de la capa de percepción; nunca se interpreta el texto como una dirección.
    """
    actual = _finito(rumbo_actual_rad, 'rumbo_actual_rad')
    if not isinstance(salidas, (tuple, list)):
        raise ValueError('salidas_relativas_invalidas')
    if any(not isinstance(s, str) for s in salidas) or len(set(salidas)) != len(salidas):
        raise ValueError('salidas_relativas_invalidas')
    offsets = {'frente': 0.0, 'izquierda': math.pi / 2.0,
               'atras': math.pi, 'derecha': -math.pi / 2.0}
    if any(s not in DIRECCIONES for s in salidas):
        raise ValueError('etiqueta_no_es_direccion_relativa')
    return {s: normalizar_angulo(actual + offsets[s]) for s in salidas}


def _rechazar(motivo: str) -> ResultadoPreparacion:
    return ResultadoPreparacion(EstadoPreparacion.RECHAZADA, motivo)


def preparar_maniobra(resultado: ResultadoOrquestacion,
                      reserva: Dictamen,
                      evidencia: EvidenciaPreparacion,
                      *, ahora_s: float) -> ResultadoPreparacion:
    """Prepara una orden a partir de propuesta, reserva y evidencia existentes.

    La función solo lee snapshots. No muta DFS/supervisor, autoriza movimiento
    ni confirma una llegada.
    """
    try:
        ahora = _finito(ahora_s, 'ahora_s')
    except ValueError:
        return _rechazar('reloj_invalido')
    if not isinstance(resultado, ResultadoOrquestacion):
        return _rechazar('resultado_orquestacion_invalido')
    propuesta = resultado.propuesta
    if (resultado.estado != 'en_curso' or resultado.accion != 'ejecutar'
            or not isinstance(propuesta, Propuesta)):
        return _rechazar('propuesta_dfs_ausente_o_invalida')
    if (resultado.id_maniobra != propuesta.id_maniobra
            or propuesta.tipo not in {'explorar', 'retroceder', 'retornar_ciclo'}
            or any(not isinstance(valor, str) or not valor.strip()
                   for valor in (propuesta.id_maniobra, propuesta.origen, propuesta.salida))):
        return _rechazar('identificador_o_tipo_de_propuesta_invalido')
    if not isinstance(reserva, Dictamen):
        return _rechazar('reserva_ausente')
    if (reserva.estado != 'en_curso' or reserva.accion != 'esperar'
            or reserva.id_maniobra != propuesta.id_maniobra):
        return _rechazar('reserva_inexistente_o_incompatible')
    inicio, limite = reserva.inicio_monotonico_s, reserva.limite_s
    try:
        inicio = _finito(inicio, 'inicio_monotonico_s')
        limite = _finito(limite, 'limite_s')
    except ValueError:
        return _rechazar('plazo_reserva_invalido')
    if inicio < 0 or limite <= 0:
        return _rechazar('plazo_reserva_invalido')
    vence = inicio + limite
    if not math.isfinite(vence):
        return _rechazar('plazo_reserva_invalido')
    if ahora < inicio:
        return _rechazar('reloj_anterior_a_reserva')
    if ahora >= vence:
        return _rechazar('reserva_expirada')
    if not isinstance(evidencia, EvidenciaPreparacion):
        return _rechazar('evidencia_preparacion_ausente')
    if (not isinstance(evidencia.sesion_odom, str) or not evidencia.sesion_odom.strip()
            or not isinstance(evidencia.nodo_actual, str) or not evidencia.nodo_actual.strip()):
        return _rechazar('identidad_o_sesion_invalida')
    if evidencia.nodo_actual != propuesta.origen:
        return _rechazar('nodo_origen_incompatible')
    if (not isinstance(evidencia.salidas_disponibles, tuple)
            or propuesta.salida not in evidencia.salidas_disponibles):
        return _rechazar('salida_no_disponible')
    if evidencia.maniobra_incompatible_activa is not False:
        return _rechazar('otra_maniobra_activa')
    if evidencia.pose_vigente is not True:
        return _rechazar('pose_ausente_o_desactualizada')
    if evidencia.scan_vigente is not True:
        return _rechazar('scan_ausente_o_desactualizado')
    if evidencia.geometria_valida is not True:
        return _rechazar('geometria_no_validada')
    if evidencia.robot_detenido is not True:
        return _rechazar('robot_no_confirmado_en_reposo')
    try:
        yaw_actual = _finito(evidencia.rumbo_actual_rad, 'rumbo_actual_rad')
        instante_pose = _finito(evidencia.instante_pose_s, 'instante_pose_s')
    except ValueError:
        return _rechazar('pose_invalida')
    if instante_pose > ahora:
        return _rechazar('pose_futura')
    if not isinstance(evidencia.rumbos_salidas_rad, Mapping):
        return _rechazar('mapa_de_rumbos_invalido')
    if propuesta.salida not in evidencia.rumbos_salidas_rad:
        return _rechazar('rumbo_de_salida_ausente')
    try:
        yaw_objetivo = _finito(evidencia.rumbos_salidas_rad[propuesta.salida],
                               'rumbo_objetivo_rad')
        delta, relativa = traducir_orientaciones(yaw_actual, yaw_objetivo)
    except ValueError as exc:
        return _rechazar(str(exc))

    orden = OrdenManiobra(
        propuesta=propuesta,
        reserva=reserva,
        sesion_odom=evidencia.sesion_odom,
        rumbo_actual_rad=normalizar_angulo(yaw_actual),
        rumbo_objetivo_rad=normalizar_angulo(yaw_objetivo),
        giro_relativo_rad=delta,
        maniobra_relativa=relativa,
        preparada_s=ahora,
        vence_s=vence,
        evidencia=evidencia,
    )
    return ResultadoPreparacion(EstadoPreparacion.PREPARADA,
                                'orden_logica_preparada_sin_autorizacion_fisica', orden)
