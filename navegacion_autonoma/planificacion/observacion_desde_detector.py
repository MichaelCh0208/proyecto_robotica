"""Puente PASIVO entre la confirmación del cruce + y la comparación geométrica.

No importa ROS ni controla el robot. Cada bandera debe representar una
confirmación del controlador, NO la observación instantánea de un solo rayo.

None = desconocido; False = salida CERRADA explícitamente confirmada.
Un detector que no confirmó una apertura NO demuestra que esté cerrada.
"""
from dataclasses import dataclass
from typing import Optional

try:
    from .confirmacion_geometrica import ObservacionCruce
except ImportError:
    from confirmacion_geometrica import ObservacionCruce


@dataclass(frozen=True)
class EvidenciaCruce:
    """Hechos ya validados por percepción y odometría, en el rumbo actual.

    cruce_confirmado: validación global del detector de fase 4 (racha y
        continuidad frontal). La salida se ignora si es False.
    apertura_izquierda_confirmada, apertura_derecha_confirmada: cada lado
        tuvo sus bordes validados, no solo indicios de anomalía.
    frente_continuo_confirmado: detector confirmó libre al menos hasta el
        umbral de continuidad especificado para ese cruce.
    regreso_transitado_confirmado: se sabe que existe el pasillo por el que
        el robot llegó; NO se infiere de una lectura trasera no realizada.
    pared_frontal_confirmada: opcional, evidencia independiente explícita
        de pared, útil en escenarios T. No equivale a 'frente no confirmado'.
    """
    yaw: float
    cruce_confirmado: bool
    apertura_izquierda_confirmada: bool
    apertura_derecha_confirmada: bool
    frente_continuo_confirmado: bool
    regreso_transitado_confirmado: bool
    pared_frontal_confirmada: bool = False


def observacion_desde_detector(evidencia: EvidenciaCruce) -> Optional[ObservacionCruce]:
    """Construye la observación solo tras confirmar el cruce.

    Ningún resultado aquí identifica un nodo DFS; debe complementarse con
    proximidad espacial e historial. No cambia las máquinas de estados.
    """
    if evidencia.frente_continuo_confirmado and evidencia.pared_frontal_confirmada:
        raise ValueError('Evidencia frontal contradictoria')
    if not evidencia.cruce_confirmado:
        return None
    if not (evidencia.apertura_izquierda_confirmada and
            evidencia.apertura_derecha_confirmada and
            evidencia.frente_continuo_confirmado):
        # Una afirmación global de cruce sin sus tres evidencias no se usa.
        return None
    return ObservacionCruce(
        yaw=evidencia.yaw,
        frente=True,
        izquierda=True,
        derecha=True,
        atras=True if evidencia.regreso_transitado_confirmado else None,
    )


def observacion_parcial(
    *, yaw: float, frente_abierto: Optional[bool] = None,
    izquierda_abierta: Optional[bool] = None,
    derecha_abierta: Optional[bool] = None,
    atras_abierto: Optional[bool] = None,
) -> ObservacionCruce:
    """Para observaciones verificadas parciales/T. None nunca significa cerrado.

    Se deben pasar valores False solo cuando una pared está realmente
    confirmada, no cuando una apertura simplemente no fue detectada.
    """
    return ObservacionCruce(yaw, frente_abierto, izquierda_abierta,
                            atras_abierto, derecha_abierta)
