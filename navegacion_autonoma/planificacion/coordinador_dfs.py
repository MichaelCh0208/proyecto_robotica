#!/usr/bin/env python3
"""Coordinador DFS conservador (v0): planifica, registra y valida tramos.

No importa ROS y NUNCA publica /cmd_vel. No ejecuta comandos externos.
Los eventos se proporcionan por un adaptador ROS futuro. Toda decisión,
confirmación y fallo requiere verificaciones explícitas.

Ejemplo: python3 coordinador_dfs.py --autoprueba
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
from enum import Enum
import json
from typing import Optional

class Estado(str, Enum):
    INICIO = 'inicio'
    OBSERVANDO = 'observando'
    RESERVADA = 'reservada'
    EJECUTANDO = 'ejecutando'
    DETENIDO = 'detenido'
    LLEGADA_CANDIDATA = 'llegada_candidata'
    ERROR = 'error'

@dataclass(frozen=True)
class Orden:
    id_maniobra: str
    origen: str
    salida: str
    tipo: str

    def __post_init__(self):
        if not all(isinstance(x, str) and x.strip() for x in (self.id_maniobra, self.origen, self.salida, self.tipo)):
            raise ValueError('La orden requiere identificadores no vacíos')
        if self.salida not in {'frente', 'izquierda', 'derecha', 'atras'}:
            raise ValueError('Salida no reconocida')
        if self.tipo not in {'explorar', 'retroceder', 'retornar_ciclo'}:
            raise ValueError('Tipo de orden no reconocido')

class CoordinadorSeguro:
    """Solo mantiene el estado de UNA orden externa DFS a la vez.

    La fuente autoritativa de órdenes y confirmaciones es el OrquestadorDFS.
    Esta clase no genera IDs, no modifica su pila y no autentica sensores.
    """
    def __init__(self):
        self.estado = Estado.INICIO
        self.orden: Optional[Orden] = None
        self.tramos = 0
        self.causa = None

    def iniciar_observacion(self):
        if self.estado != Estado.INICIO:
            raise RuntimeError('Observación inicial no permitida')
        self.estado = Estado.OBSERVANDO

    def reservar(self, orden: Orden, *, reserva_orquestador_confirmada: bool):
        if self.estado != Estado.OBSERVANDO or self.orden is not None:
            raise RuntimeError('Solo se reserva desde observación y sin orden pendiente')
        if reserva_orquestador_confirmada is not True:
            raise RuntimeError('Falta reserva real del orquestador DFS')
        self.orden = orden
        self.tramos = 0
        self.estado = Estado.RESERVADA

    def iniciar_tramo(self, *, prechecks_ros_validos: bool, publicador_exclusivo: bool):
        if self.estado not in (Estado.RESERVADA, Estado.DETENIDO):
            raise RuntimeError('No hay una maniobra preparada para continuar')
        if not (prechecks_ros_validos is True and publicador_exclusivo is True):
            self.bloquear('Prechecks ROS o exclusividad de /cmd_vel no acreditados')
            return False
        self.estado = Estado.EJECUTANDO
        return True

    def finalizar_tramo(self, *, controlador_detenido: bool, estado_controlador: str):
        if self.estado != Estado.EJECUTANDO:
            raise RuntimeError('No hay tramo en ejecución')
        if controlador_detenido is not True:
            self.bloquear('No se confirmó parada del controlador')
            return
        if estado_controlador not in {'limite_avance', 'paredes_recuperadas', 'PARADA_CIERRE', 'limite_tiempo', 'giro_completado', 'recuperacion_completada'}:
            self.bloquear('Estado de controlador desconocido o fallido: ' + str(estado_controlador))
            return
        self.tramos += 1
        self.estado = Estado.DETENIDO
        # La finalización del tramo NUNCA confirma llegada.

    def marcar_llegada_candidata(self, *, geometria_valida: bool, reposo_valido: bool,
                                 identidad_validada: bool):
        if self.estado != Estado.DETENIDO:
            raise RuntimeError('Debe detenerse antes de evaluar llegada')
        if not (geometria_valida is True and reposo_valido is True and identidad_validada is True):
            raise RuntimeError('Faltan evidencias para evaluar llegada DFS')
        self.estado = Estado.LLEGADA_CANDIDATA
        # Se exige confirmar con OrquestadorDFS fuera de esta clase.

    def finalizar_confirmacion(self, *, id_maniobra: str, orquestador_confirma: bool):
        if self.estado != Estado.LLEGADA_CANDIDATA or self.orden is None:
            raise RuntimeError('No existe llegada candidata')
        if id_maniobra != self.orden.id_maniobra or orquestador_confirma is not True:
            raise RuntimeError('Falta confirmación válida del orquestador DFS')
        self.orden = None
        self.estado = Estado.OBSERVANDO
        self.tramos = 0

    def bloquear(self, causa: str):
        if not isinstance(causa, str) or not causa.strip():
            raise ValueError('Causa de bloqueo requerida')
        self.estado = Estado.ERROR
        self.causa = causa
        # El adaptador ROS debe emitir parada física y verificar reposo.

    def resumen(self):
        return {'estado': self.estado.value, 'id_maniobra': self.orden.id_maniobra if self.orden else None,
                'tramos': self.tramos, 'causa': self.causa, 'publica_cmd_vel': False,
                'escribe_archivos': False}


def autoprueba():
    c = CoordinadorSeguro()
    c.iniciar_observacion()
    c.reservar(Orden('dfs-000002', 'N0', 'frente', 'explorar'), reserva_orquestador_confirmada=True)
    assert c.iniciar_tramo(prechecks_ros_validos=True, publicador_exclusivo=True)
    c.finalizar_tramo(controlador_detenido=True, estado_controlador='limite_avance')
    assert c.estado == Estado.DETENIDO and c.orden.id_maniobra == 'dfs-000002'
    assert c.iniciar_tramo(prechecks_ros_validos=True, publicador_exclusivo=True)
    c.finalizar_tramo(controlador_detenido=True, estado_controlador='PARADA_CIERRE')
    c.marcar_llegada_candidata(geometria_valida=True, reposo_valido=True, identidad_validada=True)
    assert c.estado == Estado.LLEGADA_CANDIDATA
    c.finalizar_confirmacion(id_maniobra='dfs-000002', orquestador_confirma=True)
    assert c.estado == Estado.OBSERVANDO and c.orden is None
    b = CoordinadorSeguro()
    b.iniciar_observacion()
    b.reservar(Orden('dfs-000001','S','frente','explorar'), reserva_orquestador_confirmada=True)
    assert not b.iniciar_tramo(prechecks_ros_validos=False, publicador_exclusivo=True)
    assert b.estado == Estado.ERROR
    return {'prueba': 'maquina_estados_sintetica', 'resultado': 'OK',
            'asegura': ['ID de maniobra constante entre tramos', 'no se confirma llegada por terminar tramo',
                        'bloqueo ante prechecks fallidos', 'confirmación DFS externa obligatoria'],
            'publica_cmd_vel': False, 'escribe_archivos': False}

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--autoprueba', action='store_true', help='Prueba lógica totalmente offline')
    args = parser.parse_args()
    if args.autoprueba:
        print(json.dumps(autoprueba(), ensure_ascii=False, indent=2))
    else:
        parser.error('Ejecuta --autoprueba; todavía no existe integración ROS activa')
