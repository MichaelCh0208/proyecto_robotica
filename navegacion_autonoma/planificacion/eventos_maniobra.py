"""Contrato independiente de ROS para eventos de maniobras del controlador.

Los eventos describen el estado observado; NO constituyen una confirmación DFS.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass

ESTADOS = frozenset({'iniciada', 'estado', 'completada', 'fallida'})
EDAD_MAXIMA_EVENTO_S = 0.70


@dataclass(frozen=True)
class EventoManiobra:
    id_maniobra: str
    evento: str
    estado_controlador: str
    instante_monotonico: float
    detalle: str = ''
    session_id: str = ''

    def __post_init__(self):
        if not isinstance(self.id_maniobra, str) or not self.id_maniobra.strip():
            raise ValueError('El identificador de maniobra no puede estar vacío')
        if self.evento not in ESTADOS:
            raise ValueError('Evento desconocido')
        if not isinstance(self.estado_controlador, str) or not self.estado_controlador:
            raise ValueError('Estado controlador vacío')
        if (isinstance(self.instante_monotonico, bool)
                or not isinstance(self.instante_monotonico, (float, int))
                or not math.isfinite(self.instante_monotonico)):
            raise ValueError('Tiempo no finito')
        if not isinstance(self.detalle, str):
            raise ValueError('Detalle inválido')
        if not isinstance(self.session_id, str):
            raise ValueError('Identidad de sesión inválida')

    def serializar(self) -> str:
        datos = {
            'id_maniobra': self.id_maniobra,
            'evento': self.evento,
            'estado_controlador': self.estado_controlador,
            'instante_monotonico': self.instante_monotonico,
            'detalle': self.detalle,
        }
        if self.session_id:
            datos['session_id'] = self.session_id
        return json.dumps(datos, ensure_ascii=False, separators=(',', ':'))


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


def validar_evento_ros(texto: str, *, session_id: str, id_maniobra: str,
                       ultimo_instante_s: float, ahora_s: float) -> EventoManiobra:
    """Valida sesión, maniobra, orden, reloj y vigencia antes de aceptar evento."""
    try:
        datos = json.loads(texto)
    except (TypeError, json.JSONDecodeError) as exc:
        raise ValueError('Evento ROS no es JSON válido') from exc
    if not isinstance(datos, dict):
        raise ValueError('Evento ROS debe ser un objeto')
    if datos.get('session_id') != session_id or datos.get('id_maniobra') != id_maniobra:
        raise ValueError('Evento de otra sesión o maniobra')
    evento = EventoManiobra(
        datos.get('id_maniobra'), datos.get('evento'), datos.get('estado_controlador'),
        datos.get('instante_monotonico'), datos.get('detalle', ''), datos.get('session_id', ''))
    t = evento.instante_monotonico
    if (t <= ultimo_instante_s or t > ahora_s
            or ahora_s - t > EDAD_MAXIMA_EVENTO_S):
        raise ValueError('Evento duplicado, tardío o fuera de orden')
    return evento
