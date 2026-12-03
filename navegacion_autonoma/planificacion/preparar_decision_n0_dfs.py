#!/usr/bin/env python3
"""Paso 13: propuesta DFS PASIVA a partir del ensayo real S -> N0.

No publica en ROS, no crea una reserva ejecutable y no autoriza movimiento.
Reproduce la confirmación pasada con sus eventos, no con el reloj del día.
"""
from __future__ import annotations
import argparse
import json
import math
from pathlib import Path
from enlace_inicio_cruce_dfs import confirmar


class EvidenciaInvalida(ValueError):
    pass


def leer(ruta: Path) -> dict:
    d = json.loads(ruta.read_text(encoding='utf-8'))
    if not isinstance(d, dict):
        raise EvidenciaInvalida(f'No es objeto JSON: {ruta}')
    return d


def preparar_decision(carpeta: Path) -> dict:
    """Rehidrata la transacción S->N0 y devuelve una propuesta no ejecutable."""
    if not carpeta.is_dir():
        raise EvidenciaInvalida('No existe la carpeta de la ejecución')
    inicio = leer(carpeta/'inicio_copia.json')
    reserva = leer(carpeta/'reserva.json')
    geom = leer(carpeta/'geometria.json')
    reposo = leer(carpeta/'reposo.json')
    anterior = leer(carpeta/'conexion_confirmada'/'conexion_s_n0.json')
    if anterior.get('estado') != 'conexion_confirmada' or anterior.get('origen') != 'S' or anterior.get('destino') != 'N0':
        raise EvidenciaInvalida('Falta conexión S->N0 confirmada')
    if anterior.get('id_maniobra') != reserva.get('id_maniobra') or anterior.get('sesion_odom') != inicio.get('sesion_odom'):
        raise EvidenciaInvalida('La confirmación no corresponde a la reserva y la sesión')
    eventos = geom.get('eventos')
    if not isinstance(eventos, list) or not eventos:
        raise EvidenciaInvalida('Faltan eventos geométricos')
    times = [e.get('instante_monotonico') for e in eventos if isinstance(e,dict)]
    if len(times) != len(eventos) or any(isinstance(t,bool) or not isinstance(t,(int,float)) or not math.isfinite(t) for t in times):
        raise EvidenciaInvalida('Instantes de eventos inválidos')
    # Replay histórico: el plazo se verifica respecto de cuando terminó el ensayo.
    instante = max(times) + 0.001
    o, resumen = confirmar(inicio, reserva, geom, reposo, instante_confirmacion_s=instante)
    if (resumen['centro_n0_odom'] != anterior.get('centro_n0_odom') or
            resumen['id_maniobra'] != anterior.get('id_maniobra') or
            resumen['nodos_confirmados'] != 2 or resumen['recorridos_confirmados'] != 1):
        raise EvidenciaInvalida('Los artefactos del ensayo no concuerdan')
    n0 = o.dfs.nodos.get('N0')
    if n0 is None or n0.salidas != ('frente','izquierda','atras','derecha') or n0.salida_regreso != 'atras':
        raise EvidenciaInvalida('Geometría topológica inesperada de N0')
    # Leer un instante posterior al último evento reconstruido de ese mismo orquestador.
    nueva = o.proponer(tiempo_s=o._ultima_hora + 0.1, limite_s=150.)
    if nueva.estado != 'en_curso' or nueva.accion != 'ejecutar' or nueva.propuesta is None:
        raise EvidenciaInvalida('DFS no emitió una propuesta desde N0')
    p = nueva.propuesta
    if p.origen != 'N0' or p.tipo != 'explorar' or p.salida not in n0.salidas or p.salida in {'atras'}:
        raise EvidenciaInvalida('Propuesta contradictoria: retorno o salida inicial incorrecta')
    yaw = reposo.get('pose_odom',{}).get('yaw')
    if isinstance(yaw,bool) or not isinstance(yaw,(int,float)) or not math.isfinite(yaw):
        raise EvidenciaInvalida('Falta rumbo de llegada válido')
    delta = {'frente': 0., 'izquierda': math.pi/2., 'derecha': -math.pi/2.}[p.salida]
    yaw_obj = math.atan2(math.sin(yaw+delta),math.cos(yaw+delta))
    return {
        'tipo':'previsualizacion_decision_n0',
        'sesion_odom':inicio['sesion_odom'],
        'conexion_previa': anterior['id_maniobra'],
        'origen':'N0', 'salida_regreso':'atras',
        'salidas_confirmadas':list(n0.salidas),
        'salidas_exploradas':['atras'],
        'decision':{'tipo':p.tipo, 'salida':p.salida, 'giro_relativo_grados':round(math.degrees(delta),6),
                    'rumbo_odom_llegada_rad':yaw,'rumbo_objetivo_teorico_rad':yaw_obj},
        'propuesta_solo_referencia':p.id_maniobra,
        'autoriza_movimiento':False,
        'advertencia':('Vista previa offline, no es reserva vigente ni evidencia de giro. '
                       'La siguiente maniobra requiere orquestación persistente, prechecks y confirmaciones ROS.')
    }


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ensayo',required=True,type=Path,help='Carpeta s_n0_... del lanzador del paso 12.3')
    parser.add_argument('--salida',type=Path,help='Guardar JSON sin sobrescribir')
    a=parser.parse_args()
    try:
        d=preparar_decision(a.ensayo)
        if a.salida:
            a.salida.parent.mkdir(parents=True,exist_ok=True)
            with a.salida.open('x',encoding='utf-8') as f:
                json.dump(d,f,ensure_ascii=False,indent=2); f.write('\n')
        print(json.dumps(d,ensure_ascii=False,indent=2))
        return 0
    except (OSError,ValueError,TypeError,RuntimeError,KeyError,json.JSONDecodeError) as exc:
        parser.exit(1,f'PREVISUALIZACIÓN RECHAZADA: {exc}\n')


if __name__=='__main__':
    raise SystemExit(main())
