"""Paso 9: valida evidencias del controlador de cruce + antes de registrar N0.

Módulo puro, sin ROS y sin control de velocidad. Consume eventos del controlador
fase 4 y JSON reposo_validado del paso 8. No afirma que una salida esté libre si
el controlador no confirmó el cruce. Las evidencias deben proceder del mismo
ensayo y de la misma sesión odométrica.
"""
from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass
from pathlib import Path

try:
    from .orquestador_dfs import OrquestadorDFS
    from .reconocimiento_espacial import Centro
    from .observacion_desde_detector import EvidenciaCruce, observacion_desde_detector
except ImportError:
    from orquestador_dfs import OrquestadorDFS
    from reconocimiento_espacial import Centro
    from observacion_desde_detector import EvidenciaCruce, observacion_desde_detector

# Formato emitido por AproximacionCruce al pasar de BUSCAR_CRUCE a APROXIMAR.
_PATRON = re.compile(
    r'^Centro=(?P<centro>-?\d+(?:\.\d+)?) odom; '
    r'faltante=(?P<faltante>\d+(?:\.\d+)?) m; '
    r'bordes=\((?P<izq>-?\d+(?:\.\d+)?),(?P<der>-?\d+(?:\.\d+)?)\); '
    r'M=(?P<ancho>\d+(?:\.\d+)?)$'
)
_ESTADOS = ('BUSCAR_CRUCE', 'APROXIMAR', 'PARADA_CENTRO')


@dataclass(frozen=True)
class GeometriaConfirmada:
    id_maniobra: str
    instante_aproximar: float
    instante_completada: float
    centro_longitudinal: float
    ancho: float
    borde_izquierdo: float
    borde_derecho: float


def validar_eventos(eventos: list[dict], id_maniobra: str) -> GeometriaConfirmada:
    if not isinstance(eventos, list) or not eventos:
        raise ValueError('No hay eventos de la maniobra')
    if not isinstance(id_maniobra, str) or not id_maniobra.strip():
        raise ValueError('Identificador requerido')
    indice = -1
    inicio = False
    datos = None
    t_aproximar = None
    t_completada = None
    tiempo_anterior = -math.inf
    for e in eventos:
        if not isinstance(e, dict) or e.get('id_maniobra') != id_maniobra:
            raise ValueError('Evento de otra maniobra o inválido')
        t = e.get('instante_monotonico')
        if isinstance(t, bool) or not isinstance(t, (int, float)) or not math.isfinite(t) or t < tiempo_anterior:
            raise ValueError('Tiempo del evento inválido o fuera de orden')
        tiempo_anterior = t
        tipo = e.get('evento')
        if tipo == 'fallida':
            raise ValueError('Maniobra fallida: no registrar raíz')
        if tipo == 'iniciada':
            if inicio or indice != -1:
                raise ValueError('Inicio duplicado')
            inicio = True
        elif tipo == 'estado':
            if not inicio or indice + 1 >= len(_ESTADOS) or e.get('estado_controlador') != _ESTADOS[indice+1]:
                raise ValueError('Secuencia de estados incompleta')
            indice += 1
            if indice == 1:
                m = _PATRON.fullmatch(str(e.get('detalle', '')))
                if m is None:
                    raise ValueError('No consta evidencia geométrica en APROXIMAR')
                datos = {k: float(v) for k, v in m.groupdict().items()}
                t_aproximar = float(t)
                if not (0.45 <= datos['ancho'] <= 1.15 and
                        abs(datos['izq']-datos['der']) <= 0.08 and
                        0.35 <= datos['faltante'] <= 1.7):
                    raise ValueError('Geometría inconsistente con cruce confirmado')
                if abs((datos['izq'] + datos['der'])/2 + datos['ancho']/2 - datos['centro']) > 0.015:
                    raise ValueError('Centro y bordes incompatibles')
        elif tipo == 'completada':
            if not inicio or indice != 2 or e.get('estado_controlador') != 'PARADA_CENTRO' or datos is None:
                raise ValueError('Completada sin aproximación geométrica previa')
            t_completada = float(t)
        else:
            raise ValueError('Tipo de evento no reconocido')
    if t_completada is None:
        raise ValueError('Falta evento completada')
    return GeometriaConfirmada(id_maniobra, t_aproximar, t_completada,
                                datos['centro'], datos['ancho'], datos['izq'], datos['der'])


def construir_raiz(evidencia_reposo: dict, captura: dict, *, id_nodo: str = 'N0') -> tuple[OrquestadorDFS, dict]:
    """Registra raíz solo con la secuencia geométrica y reposo validados.

    Requiere misma sesión odométrica (mismo ensayo); no fusionar evidencias tras
    reiniciar Gazebo. El centro 2D se aproxima desde pose final y proyección
    longitudinal; no es una medida cartográfica absoluta.
    """
    if not isinstance(evidencia_reposo, dict) or not isinstance(captura, dict):
        raise ValueError('Se requieren dos evidencias JSON')
    ident = evidencia_reposo.get('id_maniobra')
    if ident != captura.get('id_maniobra'):
        raise ValueError('Identificadores de maniobra diferentes')
    if evidencia_reposo.get('estado') != 'reposo_validado' or evidencia_reposo.get('evento_controlador_completado') is not True:
        raise ValueError('Falta confirmación física de reposo')
    if evidencia_reposo.get('centro_geometrico_validado') is True or evidencia_reposo.get('nodo_dfs_registrado') is True:
        raise ValueError('Evidencia ya marcada como procesada; revisar duplicación')
    if evidencia_reposo.get('muestras_reposo', 0) < 5:
        raise ValueError('Muestras de reposo insuficientes')
    geom = validar_eventos(captura.get('eventos'), ident)
    pose = evidencia_reposo.get('pose_odom', {})
    valores = [pose.get(k) for k in ('x','y','yaw','velocidad_lineal','velocidad_angular')]
    if any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in valores):
        raise ValueError('Pose odométrica inválida')
    x,y,yaw,v,omega = valores
    if abs(v) > 0.015 or abs(omega) > 0.05:
        raise ValueError('Robot no detenido')
    # El objetivo del controlador es una coordenada longitudinal en el marco
    # odométrico del pasillo. Se aproxima rumbo de referencia con yaw final;
    # ello es aceptable en este ensayo recto, pero debe verificarse en otros.
    s_actual = x*math.cos(yaw) + y*math.sin(yaw)
    restante = geom.centro_longitudinal - s_actual
    if not (-0.005 <= restante <= 0.040):
        raise ValueError('La pose final no es coherente con el centro longitudinal estimado')
    cx = x + restante*math.cos(yaw)
    cy = y + restante*math.sin(yaw)
    obs = observacion_desde_detector(EvidenciaCruce(
        yaw=yaw, cruce_confirmado=True,
        apertura_izquierda_confirmada=True,
        apertura_derecha_confirmada=True,
        frente_continuo_confirmado=True,
        regreso_transitado_confirmado=True,
    ))
    if obs is None:
        raise ValueError('Evidencia geométrica incompleta')
    salidas = ('frente', 'izquierda', 'atras', 'derecha')
    o = OrquestadorDFS()
    o.registrar_raiz(id_nodo, salidas, Centro(cx,cy), obs,
                    tiempo_s=geom.instante_completada)
    registro = {
        'id_maniobra': ident, 'id_nodo': id_nodo,
        'centro_estimado_odom': {'x': cx, 'y': cy},
        'salidas_confirmadas_relativas': list(salidas),
        'yaw_odom': yaw, 'centro_longitudinal_original': geom.centro_longitudinal,
        'distancia_restante_recalculada_m': restante,
        'criterios': {'fase4_aproximar_confirmada': True, 'evento_completada': True,
                     'reposo_validado': True, 'raiz_registrada': True},
        'advertencia': 'Raíz de la sesión odométrica actual; no es mapa global ni prueba independiente del detector.'
    }
    return o, registro


def cargar_json(path: str | Path) -> dict:
    with Path(path).open(encoding='utf-8') as f:
        data = json.load(f)
    if not isinstance(data, dict):
        raise ValueError('JSON raíz debe ser objeto')
    return data
