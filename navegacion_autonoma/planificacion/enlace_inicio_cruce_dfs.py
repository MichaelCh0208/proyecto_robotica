"""Paso 12: une S y N0 sólo tras una maniobra real confirmada.

No usa ROS ni publica velocidades. La reserva se guarda ANTES del movimiento.
Una reserva persistida no autentica la sesión de Gazebo: jamás mezclar ensayos,
reiniciar el mundo ni reutilizar evidencias entre la reserva y la confirmación.
"""
from __future__ import annotations
import hashlib
import json
import math
from pathlib import Path

try:
    from .orquestador_laberinto import OrquestadorLaberintoDFS
    from .reconocimiento_espacial import Centro
    from .evidencia_raiz_dfs import construir_raiz, validar_eventos
except ImportError:
    from orquestador_laberinto import OrquestadorLaberintoDFS
    from reconocimiento_espacial import Centro
    from evidencia_raiz_dfs import construir_raiz, validar_eventos


def _hash_documento(documento: dict) -> str:
    return hashlib.sha256(json.dumps(documento, sort_keys=True,
               ensure_ascii=False, separators=(',', ':')).encode('utf-8')).hexdigest()


def _validar_inicio(inicio: dict):
    if not isinstance(inicio, dict) or inicio.get('estado') != 'inicio_validado':
        raise ValueError('S no posee evidencia de inicio validada')
    if any(inicio.get(c) is not True for c in
           ('odometria_reciente', 'scan_reciente', 'robot_detenido', 'entrada_habilitada')):
        raise ValueError('Inicio incompleto')
    pose = inicio.get('pose_odom')
    geom = inicio.get('geometria_local')
    if not isinstance(pose, dict) or not isinstance(geom, dict) or geom.get('frente_sin_obstaculo_proximo') is not True:
        raise ValueError('Falta pose o evidencia de pasillo')
    valores = [pose.get(c) for c in ('x', 'y', 'yaw', 'velocidad_lineal', 'velocidad_angular')]
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in valores):
        raise ValueError('Pose de S inválida')
    if abs(pose['velocidad_lineal']) > .015 or abs(pose['velocidad_angular']) > .05:
        raise ValueError('S no está en reposo')
    if not isinstance(inicio.get('sesion_odom'), str) or not inicio['sesion_odom'].strip():
        raise ValueError('Sesión de S inválida')
    return pose, geom


def _crear_orquestador(inicio: dict) -> OrquestadorLaberintoDFS:
    pose, _ = _validar_inicio(inicio)
    o = OrquestadorLaberintoDFS(sesion_odom=inicio['sesion_odom'])
    o.registrar_inicio(Centro(pose['x'], pose['y']), tiempo_s=0.,
                       odometria_reciente=True, robot_detenido=True,
                       entrada_habilitada=True)
    return o


def preparar(inicio: dict, *, instante_reserva_s: float, plazo_maniobra_s: float = 150.) -> dict:
    """Reserva una propuesta y su identificador para usarlo en --mover y monitores.

    instante_reserva_s: time.monotonic() del proceso que prepara la reserva.
    La reserva sólo vale en este arranque del sistema operativo y de Gazebo.
    """
    if isinstance(instante_reserva_s, bool) or not isinstance(instante_reserva_s, (int, float)) or not math.isfinite(instante_reserva_s) or instante_reserva_s <= 0:
        raise ValueError('Reloj monotónico de reserva inválido')
    if isinstance(plazo_maniobra_s, bool) or not isinstance(plazo_maniobra_s, (int, float)) or not math.isfinite(plazo_maniobra_s) or plazo_maniobra_s <= 0:
        raise ValueError('Plazo inválido')
    o = _crear_orquestador(inicio)
    resultado = o.proponer(tiempo_s=1., limite_s=plazo_maniobra_s)
    if resultado.estado != 'en_curso' or resultado.accion != 'ejecutar':
        raise RuntimeError('DFS no generó propuesta')
    p = resultado.propuesta
    if p.origen != 'S' or p.tipo != 'explorar' or p.salida != 'frente':
        raise RuntimeError('La primera propuesta no es S/frente')
    return {'version': 1, 'tipo': 'reserva_s_n0', 'sesion_odom': inicio['sesion_odom'],
            'huella_inicio_sha256': _hash_documento(inicio),
            'instante_reserva_monotonico': float(instante_reserva_s),
            'plazo_maniobra_s': float(plazo_maniobra_s),
            'id_maniobra': p.id_maniobra, 'origen': p.origen,
            'salida': p.salida, 'destino': 'N0', 'estado': 'pendiente',
            'advertencia': 'NO reiniciar Gazebo, odometría, ROS ni reutilizar esta reserva.'}


def confirmar(inicio: dict, reserva: dict, geometria: dict, reposo: dict,
              *, instante_confirmacion_s: float) -> tuple[OrquestadorLaberintoDFS, dict]:
    """Valida evidencia y confirma conexión S->N0 en un nuevo orquestador rehidratado.

    Importante: es una reconstrucción offline del estado inicial; no sincroniza
    procesos autónomos ROS en memoria. La reserva impide confirmación sin propuesta.
    """
    _validar_inicio(inicio)
    if not isinstance(reserva, dict) or reserva.get('version') != 1 or reserva.get('tipo') != 'reserva_s_n0' or reserva.get('estado') != 'pendiente':
        raise ValueError('Reserva inválida')
    if reserva.get('sesion_odom') != inicio['sesion_odom'] or reserva.get('huella_inicio_sha256') != _hash_documento(inicio):
        raise ValueError('La reserva no corresponde al archivo de inicio')
    if (reserva.get('origen'), reserva.get('salida'), reserva.get('destino')) != ('S','frente','N0'):
        raise ValueError('Propuesta distinta de S/frente/N0')
    t_reserva = reserva.get('instante_reserva_monotonico')
    plazo = reserva.get('plazo_maniobra_s')
    if any(isinstance(v, bool) or not isinstance(v, (int,float)) or not math.isfinite(v) for v in (t_reserva,plazo,instante_confirmacion_s)):
        raise ValueError('Relojes inválidos')
    if t_reserva <= 0 or plazo <= 0 or instante_confirmacion_s <= t_reserva:
        raise ValueError('Tiempos de reserva/confirmación incompatibles')
    ident = reserva.get('id_maniobra')
    if geometria.get('id_maniobra') != ident or reposo.get('id_maniobra') != ident:
        raise ValueError('Las evidencias no pertenecen a la propuesta DFS')
    if geometria.get('estado_captura') != 'geometria_fase4_confirmada':
        raise ValueError('Geometría no confirmada')
    geom = validar_eventos(geometria.get('eventos'), ident)
    if geometria['eventos'][0]['instante_monotonico'] < t_reserva or geom.instante_completada > instante_confirmacion_s:
        raise ValueError('Los eventos no pertenecen al intervalo de la reserva')
    if geom.instante_completada - t_reserva > plazo:
        raise ValueError('Tiempo de maniobra agotado; no registrar arista')
    # Reutilizar toda la verificación de pose y geometría ya probada en paso 9.
    raiz_aislada, diagnostico = construir_raiz(reposo, geometria, id_nodo='N0')
    candidato = raiz_aislada.reconocedor.nodos[0]
    pose_inicio, geom_inicio = _validar_inicio(inicio)
    centro = candidato.centro
    dx = centro.x-pose_inicio['x']; dy=centro.y-pose_inicio['y']
    yaw0 = pose_inicio['yaw']
    longitudinal = dx*math.cos(yaw0)+dy*math.sin(yaw0)
    lateral = -dx*math.sin(yaw0)+dy*math.cos(yaw0)
    if longitudinal <= .30 or abs(lateral) > .35:
        raise ValueError('N0 incompatible con pasillo de entrada y rumbo inicial')
    if abs(math.atan2(math.sin(reposo['pose_odom']['yaw']-yaw0),
                       math.cos(reposo['pose_odom']['yaw']-yaw0))) > math.radians(15):
        raise ValueError('Cambio de rumbo incompatible con aproximación recta')
    if abs(geom.ancho-geom_inicio['ancho_estimado_m']) > .15:
        raise ValueError('Ancho incompatible con el pasillo de S')
    o = _crear_orquestador(inicio)
    r = o.proponer(tiempo_s=1., limite_s=plazo)
    if r.id_maniobra != ident:
        raise ValueError('La propuesta rehidratada no coincide con la reserva')
    # Rehidratar reloj del orquestador desde evidencias externas en su eje local.
    t_final = geom.instante_completada - t_reserva + 1.
    if t_final > 1. + plazo:
        raise ValueError('Plazo excedido')
    r2 = o.confirmar_llegada(ident,'N0',('frente','izquierda','atras','derecha'),
         'atras',centro,candidato.geometria,tiempo_s=t_final,
         controlador_confirma_llegada=True, robot_detenido_confirmado=True)
    if r2.estado != 'llegada_registrada':
        raise RuntimeError('El orquestador no confirmó la llegada')
    nodos, aristas = o.registro.grafo_confirmado()
    if len(nodos) != 2 or aristas != [('S','N0',ident)]:
        raise RuntimeError('El grafo no coincide con S -> N0')
    resumen = {'sesion_odom':inicio['sesion_odom'], 'id_maniobra':ident,
               'estado':'conexion_confirmada', 'origen':'S','destino':'N0',
               'centro_n0_odom':{'x':centro.x,'y':centro.y},
               'distancia_longitudinal_desde_s_m':longitudinal,
               'desviacion_lateral_desde_s_m':lateral,
               'geometria': 'fase4_confirmada', 'reposo':'reposo_validado',
               'nodos_confirmados':len(nodos), 'recorridos_confirmados':len(aristas),
               'advertencia':'Registro offline de un recorrido supervisado; no habilita aún otros movimientos DFS.'}
    return o, resumen
