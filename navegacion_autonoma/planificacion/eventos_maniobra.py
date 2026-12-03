"""Contrato independiente de ROS para eventos de maniobras del controlador.

Los eventos describen el estado observado; NO constituyen una confirmación DFS.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass

ESTADOS = frozenset({'iniciada', 'estado', 'completada', 'fallida'})


@dataclass(frozen=True)
class EventoManiobra:
    id_maniobra: str
    evento: str
    estado_controlador: str
    instante_monotonico: float
    detalle: str = ''

    def __post_init__(self):
        if not isinstance(self.id_maniobra, str) or not self.id_maniobra.strip():
            raise ValueError('El identificador de maniobra no puede estar vacío')
        if self.evento not in ESTADOS:
            raise ValueError('Evento desconocido')
        if not isinstance(self.estado_controlador, str) or not self.estado_controlador:
            raise ValueError('Estado controlador vacío')
        if not isinstance(self.instante_monotonico, (float, int)) or not math.isfinite(self.instante_monotonico):
            raise ValueError('Tiempo no finito')
        if not isinstance(self.detalle, str):
            raise ValueError('Detalle inválido')

    def serializar(self) -> str:
        return json.dumps({
            'id_maniobra': self.id_maniobra,
            'evento': self.evento,
            'estado_controlador': self.estado_controlador,
            'instante_monotonico': self.instante_monotonico,
            'detalle': self.detalle,
        }, ensure_ascii=False, separators=(',', ':'))


def puede_ordenar_velocidad(*, publicadores: int, suscriptores: int,
                           lecturas_recientes: bool, bloqueado: bool) -> bool:
    """Regla conservadora: el controlador es el único publicador y existe puente.

    publicadores incluye al controlador actual. Esta comprobación del grafo ROS
    es auxiliar y no sustituye exclusividad a nivel de arquitectura.
    """
    return (isinstance(publicadores, int) and not isinstance(publicadores, bool)
            and isinstance(suscriptores, int) and not isinstance(suscriptores, bool)
            and publicadores == 1 and suscriptores >= 1
            and lecturas_recientes is True and bloqueado is False)
