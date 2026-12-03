"""Recorrido DFS determinista S → N0 → N1 → N0 → N2, totalmente offline."""
from __future__ import annotations

import math

try:
    from .adaptadores_maniobra import AdaptadorSinteticoDeterminista, llegada_sintetica
    from .confirmacion_geometrica import ObservacionCruce
    from .contrato_maniobras_dfs import EvidenciaPreparacion
    from .ejecutor_dfs import EjecutorDFS, EstadoEjecutor
    from .orquestador_dfs import OrquestadorDFS
    from .reconocimiento_espacial import Centro
except ImportError:
    from adaptadores_maniobra import AdaptadorSinteticoDeterminista, llegada_sintetica
    from confirmacion_geometrica import ObservacionCruce
    from contrato_maniobras_dfs import EvidenciaPreparacion
    from ejecutor_dfs import EjecutorDFS, EstadoEjecutor
    from orquestador_dfs import OrquestadorDFS
    from reconocimiento_espacial import Centro


def _geometria(yaw: float) -> ObservacionCruce:
    return ObservacionCruce(yaw, frente=True, izquierda=True, atras=True, derecha=True)


def ejecutar_escenario_sintetico() -> dict:
    """Ejecuta cuatro transacciones usando solo el orquestador y el adaptador puro."""
    salidas_n0 = ('frente', 'izquierda', 'atras', 'derecha')
    centros = {'N0': Centro(1.0, 0.0), 'N1': Centro(2.0, 0.0),
               'N2': Centro(1.0, 1.0)}
    planes = (
        ('explorar', 'S', 'frente', 'N0', salidas_n0, 'atras'),
        ('explorar', 'N0', 'frente', 'N1', ('atras',), 'atras'),
        ('retroceder', 'N1', 'atras', 'N0', salidas_n0, 'frente'),
        ('explorar', 'N0', 'izquierda', 'N2', ('atras',), 'atras'),
    )
    llegadas_generadas = 0

    def crear_llegada(orden, ahora_s):
        nonlocal llegadas_generadas
        index = llegadas_generadas
        llegadas_generadas += 1
        esperado = planes[index]
        if (orden.propuesta.tipo, orden.nodo_origen, orden.salida_dfs) != esperado[:3]:
            raise RuntimeError('La topología DFS no coincide con la ruta sintética')
        _, _, _, id_nodo, salidas, regreso = esperado
        return llegada_sintetica(id_nodo, salidas, regreso, centros[id_nodo],
                                  _geometria(orden.rumbo_objetivo_rad), ahora_s + .05)

    orquestador = OrquestadorDFS()
    orquestador.registrar_raiz('S', ('frente',), Centro(0.0, 0.0), _geometria(0.0),
                               tiempo_s=0.0)
    adaptador = AdaptadorSinteticoDeterminista(crear_llegada)
    ejecutor = EjecutorDFS(orquestador, adaptador)
    yaw_actual = 0.0
    reloj = 1.0
    secuencia = ['S']
    ordenes = []
    for paso, plan in enumerate(planes):
        resultado = orquestador.proponer(tiempo_s=reloj, limite_s=10.0)
        reloj += .01
        nodo = plan[1]
        # Los rumbos son referencias topológicas globales fijas en N0. Al volver
        # desde N1 el robot llega mirando a pi; no se reetiquetan salidas DFS.
        rumbos_nodo = {
            'S': {'frente': 0.0},
            'N0': {'frente': 0.0, 'izquierda': math.pi/2,
                   'atras': math.pi, 'derecha': -math.pi/2},
            'N1': {'atras': math.pi},
        }[nodo]
        salidas = tuple(orquestador.dfs.nodos[nodo].salidas)
        evidencia = EvidenciaPreparacion(
            sesion_odom='odom-sintetica', nodo_actual=nodo,
            salidas_disponibles=salidas, rumbo_actual_rad=yaw_actual,
            rumbos_salidas_rad=dict(rumbos_nodo), instante_pose_s=reloj,
            pose_vigente=True, scan_vigente=True, geometria_valida=True,
            robot_detenido=True)
        preparado = ejecutor.preparar(resultado, evidencia, ahora_s=reloj)
        if not preparado.preparada:
            raise RuntimeError(f'No se preparó la maniobra sintética: {preparado.motivo}')
        ordenes.append(preparado.orden)
        ejecucion = ejecutor.ejecutar(evidencia, ahora_s=reloj + .01)
        if ejecucion.estado is not EstadoEjecutor.CONFIRMADO:
            raise RuntimeError(f'No se confirmó el paso sintético: {ejecucion.detalle}')
        secuencia.append(plan[3])
        yaw_actual = preparado.orden.rumbo_objetivo_rad
        reloj = orquestador._ultima_hora + .01
    return {'secuencia': tuple(secuencia), 'ordenes': tuple(ordenes),
            'estados': tuple(o.maniobra_relativa.value for o in ordenes),
            'ids': tuple(adaptador.ordenes), 'orquestador': orquestador}


if __name__ == '__main__':
    resultado = ejecutar_escenario_sintetico()
    print(' → '.join(resultado['secuencia']))
