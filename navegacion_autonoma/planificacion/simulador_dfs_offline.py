#!/usr/bin/env python3
"""Etapa 15.1: prueba sintética del ciclo DFS, SIN ROS NI MOVIMIENTO.

Copiar a navegacion_autonoma/planificacion/simulador_dfs_offline.py y ejecutar
con python3. No guarda eventos, no altera resultados previos.

No utilizar los resultados sintéticos para certificar movimientos reales.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

# Admite ejecución dentro del directorio planificacion del proyecto.
try:
    from .orquestador_laberinto import OrquestadorLaberintoDFS
    from .reconocimiento_espacial import Centro
    from .confirmacion_geometrica import ObservacionCruce
except ImportError:
    from orquestador_laberinto import OrquestadorLaberintoDFS
    from reconocimiento_espacial import Centro
    from confirmacion_geometrica import ObservacionCruce


def comprobar(condicion: bool, mensaje: str) -> None:
    if not condicion:
        raise AssertionError(mensaje)


def proponer(o: OrquestadorLaberintoDFS, tiempo: float, origen: str, tipo: str, salida: str):
    r = o.proponer(tiempo_s=tiempo, limite_s=120.0)
    comprobar(r.estado == 'en_curso' and r.accion == 'ejecutar',
             f'Propuesta inesperada desde {origen}: {r}')
    p = r.propuesta
    comprobar(p is not None and (p.origen, p.tipo, p.salida) == (origen, tipo, salida),
             f'Decisión DFS inesperada: {p}')
    comprobar(o.dfs.pendiente is not None and o.dfs.pendiente.id_maniobra == p.id_maniobra,
             'No se conserva reserva pendiente')
    return p


def llegada(o: OrquestadorLaberintoDFS, p, *, destino: str,
            salidas: tuple[str, ...], regreso: str, x: float, y: float,
            geometria: ObservacionCruce, tiempo: float) -> None:
    # SOLO en esta prueba de lógica, ambas banderas simulan validaciones externas.
    # En ejecución ROS real jamás se deben fijar a True sin evidencia verificable.
    r = o.confirmar_llegada(
        p.id_maniobra, destino, salidas, regreso,
        Centro(x, y), geometria,
        tiempo_s=tiempo,
        controlador_confirma_llegada=True,
        robot_detenido_confirmado=True,
    )
    comprobar(r.estado == 'llegada_registrada', f'Llegada no aceptada: {r}')
    comprobar(o.dfs.pendiente is None, 'La propuesta no se consumió')


def ejecutar():
    o = OrquestadorLaberintoDFS(sesion_odom='SINTETICA-ETAPA-15-1')
    o.registrar_inicio(
        Centro(0.0, 0.0), tiempo_s=0.0,
        odometria_reciente=True, robot_detenido=True,
        entrada_habilitada=True,
    )
    geom_n0 = ObservacionCruce(
        yaw=0.0, frente=True, izquierda=True, atras=True, derecha=True
    )
    geom_n1 = ObservacionCruce(
        yaw=0.0, frente=False, izquierda=False, atras=True, derecha=False
    )

    p1 = proponer(o, 1.0, 'S', 'explorar', 'frente')
    llegada(o, p1, destino='N0', salidas=('frente','izquierda','atras','derecha'),
            regreso='atras', x=2.0, y=0.0, geometria=geom_n0, tiempo=2.0)

    p2 = proponer(o, 3.0, 'N0', 'explorar', 'frente')
    # Una fase de seguimiento puede producir varios tramos; NO confirma llegada.
    o.evento_parcial(p2.id_maniobra, 'tramo_completado', tiempo_s=3.25)
    comprobar(o.dfs.pendiente is not None, 'Un tramo parcial no debe cerrar maniobra')
    llegada(o, p2, destino='N1', salidas=('atras',), regreso='atras',
            x=5.0, y=0.0, geometria=geom_n1, tiempo=4.0)

    p3 = proponer(o, 5.0, 'N1', 'retroceder', 'atras')
    llegada(o, p3, destino='N0', salidas=('frente','izquierda','atras','derecha'),
            regreso='atras', x=2.0, y=0.0, geometria=geom_n0, tiempo=6.0)

    p4 = o.proponer(tiempo_s=7.0, limite_s=120.0)
    comprobar(p4.estado == 'en_curso', 'DFS debería continuar desde N0')
    comprobar(p4.propuesta is not None and p4.propuesta.origen == 'N0'
             and p4.propuesta.tipo == 'explorar' and p4.propuesta.salida != 'frente',
             f'DFS debería elegir otra salida de N0: {p4.propuesta}')

    nodos, aristas = o.registro.grafo_confirmado()
    informe = {
        'tipo': 'PRUEBA_SINTETICA_NO_ES_EVIDENCIA_REAL',
        'sesion': o.sesion_odom,
        'nodos_grafo': sorted(nodos),
        'aristas_confirmadas': aristas,
        'maniobras_confirmadas': [p1.id_maniobra, p2.id_maniobra, p3.id_maniobra],
        'decision_siguiente': {
            'id_maniobra': p4.propuesta.id_maniobra,
            'origen': p4.propuesta.origen,
            'tipo': p4.propuesta.tipo,
            'salida': p4.propuesta.salida,
        },
        'publica_cmd_vel': False,
        'escribe_archivos': False,
    }
    print(json.dumps(informe, ensure_ascii=False, indent=2))
    print('\nOK: ciclo DFS sintético con retorno y nueva exploración.')


if __name__ == '__main__':
    try:
        ejecutar()
    except Exception as exc:
        print(f'PRUEBA FALLIDA: {type(exc).__name__}: {exc}', file=sys.stderr)
        sys.exit(1)
