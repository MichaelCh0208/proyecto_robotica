"""Interfaz offline para adaptadores de maniobra y adaptador sintético.

Este módulo no importa ROS y no contiene publicación de velocidades.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Callable, Iterable, Optional, Protocol

try:
    from .contrato_maniobras_dfs import OrdenManiobra
    from .confirmacion_geometrica import ObservacionCruce
    from .reconocimiento_espacial import Centro
    from .validacion_llegada_ros import PoseReposo
    from .validador_callejon_terminal import ResultadoCallejon
except ImportError:
    from contrato_maniobras_dfs import OrdenManiobra
    from confirmacion_geometrica import ObservacionCruce
    from reconocimiento_espacial import Centro
    from validacion_llegada_ros import PoseReposo
    from validador_callejon_terminal import ResultadoCallejon


class TipoEventoAdaptador(str, Enum):
    INICIADA = 'iniciada'
    ESTADO = 'estado'
    GIRO_COMPLETADO = 'giro_completado'
    TRAMO_COMPLETADO = 'tramo_completado'
    COMPLETADA = 'completada'
    FALLIDA = 'fallida'
    CANCELADA = 'cancelada'


@dataclass(frozen=True)
class DatosLlegada:
    """Evidencia externa recibida al terminar una maniobra."""
    id_nodo: str
    salidas: tuple[str, ...]
    salida_regreso: str
    centro: Centro
    geometria: ObservacionCruce
    controlador_confirma_llegada: bool
    robot_detenido_confirmado: bool
    scans_s: tuple[float, ...]
    poses_reposo: tuple[PoseReposo, ...]
    sesion_id: Optional[str] = None
    validacion_terminal: Optional[ResultadoCallejon] = None


@dataclass(frozen=True)
class EventoAdaptador:
    id_maniobra: str
    tipo: TipoEventoAdaptador
    instante_s: float
    estado_controlador: Optional[str] = None
    detalle: str = ''
    llegada: Optional[DatosLlegada] = None
    session_id: Optional[str] = None


class AdaptadorManiobra(Protocol):
    def iniciar(self, orden: OrdenManiobra, ahora_s: float) -> Iterable[EventoAdaptador]:
        """Inicia una ejecución y entrega eventos; nunca confirma DFS."""

    def cancelar(self, orden: OrdenManiobra, ahora_s: float) -> EventoAdaptador:
        """Solicita cancelación y reporta el evento correspondiente."""


class AdaptadorSinteticoDeterminista:
    """Adaptador reproducible de eventos y llegada; no mueve hardware."""
    def __init__(self, llegadas: dict[str, DatosLlegada] | Callable[
            [OrdenManiobra, float], DatosLlegada]):
        self._llegadas = llegadas if callable(llegadas) else dict(llegadas)
        self.ordenes: list[str] = []

    def iniciar(self, orden: OrdenManiobra, ahora_s: float) -> tuple[EventoAdaptador, ...]:
        if callable(self._llegadas):
            llegada = self._llegadas(orden, ahora_s)
        elif orden.id_maniobra in self._llegadas:
            llegada = self._llegadas[orden.id_maniobra]
        else:
            return (EventoAdaptador(orden.id_maniobra, TipoEventoAdaptador.FALLIDA,
                                    ahora_s + .01, detalle='llegada_sintetica_ausente'),)
        self.ordenes.append(orden.id_maniobra)
        base = ahora_s + .01
        return (
            EventoAdaptador(orden.id_maniobra, TipoEventoAdaptador.INICIADA, base),
            EventoAdaptador(orden.id_maniobra, TipoEventoAdaptador.ESTADO, base + .01,
                            'BUSCAR_CRUCE'),
            EventoAdaptador(orden.id_maniobra, TipoEventoAdaptador.ESTADO, base + .02,
                            'APROXIMAR'),
            EventoAdaptador(orden.id_maniobra, TipoEventoAdaptador.ESTADO, base + .03,
                            'PARADA_CENTRO'),
            EventoAdaptador(orden.id_maniobra, TipoEventoAdaptador.COMPLETADA, base + .04,
                            'PARADA_CENTRO', llegada=llegada),
        )

    def cancelar(self, orden: OrdenManiobra, ahora_s: float) -> EventoAdaptador:
        return EventoAdaptador(orden.id_maniobra, TipoEventoAdaptador.CANCELADA,
                               ahora_s, detalle='cancelacion_sintetica')


def llegada_sintetica(id_nodo: str, salidas: tuple[str, ...], salida_regreso: str,
                      centro: Centro, geometria: ObservacionCruce,
                      instante_s: float) -> DatosLlegada:
    """Construye muestras deterministas suficientes para validar reposo offline."""
    fin = instante_s + .04
    # Margen frente al límite temporal de 0.4 s del validador.
    poses = tuple(PoseReposo(centro.x, centro.y, geometria.yaw, 0.0, 0.0,
                             fin + .11 * i) for i in range(5))
    scans = tuple(fin + .11 * i for i in range(5))
    return DatosLlegada(id_nodo, tuple(salidas), salida_regreso, centro, geometria,
                        True, True, scans, poses)
