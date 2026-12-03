import math
import sys
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE))

from adaptadores_maniobra import (
    AdaptadorSinteticoDeterminista, EventoAdaptador, TipoEventoAdaptador,
    llegada_sintetica,
)
from confirmacion_geometrica import ObservacionCruce
from contrato_maniobras_dfs import EvidenciaPreparacion, ManiobraRelativa
from ejecutor_dfs import EjecutorDFS, EstadoEjecutor
from escenario_dfs_sintetico import ejecutar_escenario_sintetico
from orquestador_dfs import OrquestadorDFS
from reconocimiento_espacial import Centro
from seguimiento_pasillo_core import MAX_AVANCE, SeguimientoPasilloCore


def geometria(yaw=0.0):
    return ObservacionCruce(yaw, frente=True, izquierda=True, atras=True, derecha=True)


class AdaptadorCancelacion:
    def __init__(self):
        self.llamadas = 0

    def iniciar(self, orden, ahora_s):
        self.llamadas += 1
        return (EventoAdaptador(orden.id_maniobra, TipoEventoAdaptador.CANCELADA,
                                ahora_s + .01),)

    def cancelar(self, orden, ahora_s):
        return EventoAdaptador(orden.id_maniobra, TipoEventoAdaptador.CANCELADA,
                               ahora_s, detalle='solicitada_por_ejecutor')


class TestEjecutorDFS(unittest.TestCase):
    def setUp(self):
        self.orq = OrquestadorDFS()
        self.orq.registrar_raiz('S', ('frente',), Centro(0, 0), geometria(),
                                tiempo_s=0)
        self.llegada = llegada_sintetica('N0', ('atras',), 'atras',
                                         Centro(1, 0), geometria(), 1.15)
        self.adaptador = AdaptadorSinteticoDeterminista(
            lambda orden, ahora: self.llegada)
        self.ejecutor = EjecutorDFS(self.orq, self.adaptador)
        self.resultado = self.orq.proponer(tiempo_s=1, limite_s=10)
        self.rumbos = {'frente': 0.0}
        self.evidencia = EvidenciaPreparacion(
            'odom-1', 'S', ('frente',), 0.0, self.rumbos, 1.05,
            True, True, True, True)
        self.preparar()

    def preparar(self):
        r = self.ejecutor.preparar(self.resultado, self.evidencia, ahora_s=1.1)
        self.assertTrue(r.preparada, r.motivo)
        return r.orden

    def test_ejecucion_valida_llegada_independientemente_y_confirma_dfs(self):
        r = self.ejecutor.ejecutar(self.evidencia, ahora_s=1.11)
        self.assertEqual(r.estado, EstadoEjecutor.CONFIRMADO, r.detalle)
        self.assertEqual(self.orq.dfs.pila, ['S', 'N0'])
        self.assertIsNone(self.orq.dfs.pendiente)
        self.assertEqual(self.orq.supervisor.estado, 'libre')

    def test_reserva_expirada_despues_de_preparar_no_inicia_adaptador(self):
        r = self.ejecutor.ejecutar(self.evidencia, ahora_s=11.0)
        self.assertEqual(r.estado, EstadoEjecutor.BLOQUEADO)
        self.assertEqual(self.adaptador.ordenes, [])
        self.assertEqual(self.orq.supervisor.estado, 'bloqueado')
        self.assertEqual(self.orq.dfs.bloqueo, 'tiempo_agotado')

    def test_reserva_expira_durante_validacion_y_no_confirma_llegada(self):
        tardia = llegada_sintetica('N0', ('atras',), 'atras', Centro(1, 0),
                                   geometria(), 10.6)
        self.adaptador = AdaptadorSinteticoDeterminista(lambda orden, ahora: tardia)
        self.ejecutor = EjecutorDFS(self.orq, self.adaptador)
        self.preparar()
        r = self.ejecutor.ejecutar(self.evidencia, ahora_s=1.11)
        self.assertEqual(r.estado, EstadoEjecutor.BLOQUEADO)
        self.assertIn('reserva_expirada_antes_de_confirmar', r.detalle)
        self.assertNotIn('N0', self.orq.dfs.nodos)
        self.assertEqual(self.orq.dfs.bloqueo, 'tiempo_agotado')

    def test_cambio_en_mapa_mutable_se_detecta_y_snapshot_no_cambia(self):
        orden = self.ejecutor._orden
        self.assertEqual(orden.evidencia.rumbos_salidas_rad['frente'], 0.0)
        self.rumbos['frente'] = math.pi / 2
        r = self.ejecutor.ejecutar(self.evidencia, ahora_s=1.11)
        self.assertEqual(r.estado, EstadoEjecutor.BLOQUEADO)
        self.assertIn('evidencia_cambio', r.detalle)
        self.assertEqual(orden.evidencia.rumbos_salidas_rad['frente'], 0.0)
        self.assertEqual(self.adaptador.ordenes, [])

    def test_evidencia_pierde_vigencia_antes_de_ejecutar(self):
        r = self.ejecutor.ejecutar(replace(self.evidencia, scan_vigente=False),
                                   ahora_s=1.11)
        self.assertEqual(r.estado, EstadoEjecutor.BLOQUEADO)
        self.assertIn('evidencia_cambio', r.detalle)
        self.assertEqual(self.adaptador.ordenes, [])

    def test_ruido_odom_menor_a_tolerancia_existente_no_rechaza(self):
        actual = replace(self.evidencia, rumbo_actual_rad=math.radians(.5),
                         instante_pose_s=1.11)
        r = self.ejecutor.ejecutar(actual, ahora_s=1.12)
        self.assertEqual(r.estado, EstadoEjecutor.CONFIRMADO, r.detalle)

    def test_cambio_angular_mayor_a_tolerancia_existente_rechaza(self):
        actual = replace(self.evidencia, rumbo_actual_rad=math.radians(13),
                         instante_pose_s=1.11)
        r = self.ejecutor.ejecutar(actual, ahora_s=1.12)
        self.assertEqual(r.estado, EstadoEjecutor.BLOQUEADO)
        self.assertEqual(self.adaptador.ordenes, [])

    def test_mapa_de_rumbos_actual_invalido_bloquea_sin_excepcion(self):
        actual = replace(self.evidencia, rumbos_salidas_rad=None,
                         instante_pose_s=1.11)
        r = self.ejecutor.ejecutar(actual, ahora_s=1.12)
        self.assertEqual(r.estado, EstadoEjecutor.BLOQUEADO)
        self.assertIn('evidencia_cambio', r.detalle)
        self.assertEqual(self.adaptador.ordenes, [])

    def test_cancelacion_bloquea_y_no_confirma_transaccion(self):
        cancel = AdaptadorCancelacion()
        self.ejecutor = EjecutorDFS(self.orq, cancel)
        self.preparar()
        r = self.ejecutor.ejecutar(self.evidencia, ahora_s=1.11)
        self.assertEqual(r.estado, EstadoEjecutor.CANCELADO)
        self.assertEqual(self.orq.supervisor.estado, 'bloqueado')
        self.assertIsNotNone(self.orq.dfs.pendiente)
        self.assertEqual(cancel.llamadas, 1)

    def test_solicitud_cancelar_se_entrega_al_adaptador(self):
        cancel = AdaptadorCancelacion()
        self.ejecutor = EjecutorDFS(self.orq, cancel)
        self.preparar()
        self.ejecutor.estado = EstadoEjecutor.EJECUTANDO
        r = self.ejecutor.cancelar(ahora_s=1.2)
        self.assertEqual(r.estado, EstadoEjecutor.CANCELADO)
        self.assertEqual(self.orq.supervisor.estado, 'bloqueado')
        self.assertIsNotNone(self.orq.dfs.pendiente)

    def test_evento_con_id_incompatible_bloquea(self):
        self.ejecutor.estado = EstadoEjecutor.EJECUTANDO
        r = self.ejecutor.procesar_eventos((EventoAdaptador(
            'otro-id', TipoEventoAdaptador.INICIADA, 1.2),))
        self.assertEqual(r.estado, EstadoEjecutor.BLOQUEADO)
        self.assertEqual(self.orq.dfs.bloqueo, 'datos_invalidos')

    def test_retorno_no_impone_sentido_fisico_y_rotulos_siguen_topologia(self):
        ruta = ejecutar_escenario_sintetico()
        self.assertEqual(ruta['secuencia'], ('S', 'N0', 'N1', 'N0', 'N2'))
        self.assertEqual(ruta['ordenes'][2].maniobra_relativa, ManiobraRelativa.RETORNO)
        # La etiqueta persistente izquierda en N0 apunta a yaw pi/2 aunque el
        # robot vuelve al nodo con yaw pi: la maniobra relativa resulta derecha.
        self.assertAlmostEqual(ruta['ordenes'][3].rumbo_objetivo_rad, math.pi / 2)
        self.assertEqual(ruta['ordenes'][3].maniobra_relativa, ManiobraRelativa.DERECHA)

    def test_evidencia_de_llegada_insuficiente_no_confirma(self):
        llegada = replace(self.llegada, poses_reposo=self.llegada.poses_reposo[:2])
        self.adaptador = AdaptadorSinteticoDeterminista(lambda orden, ahora: llegada)
        self.ejecutor = EjecutorDFS(self.orq, self.adaptador)
        self.preparar()
        r = self.ejecutor.ejecutar(self.evidencia, ahora_s=1.11)
        self.assertEqual(r.estado, EstadoEjecutor.BLOQUEADO)
        self.assertIsNotNone(self.orq.dfs.pendiente)

    def test_centro_reportado_debe_coincidir_con_odom_final(self):
        llegada = replace(self.llegada, centro=Centro(1.3, 0.0))
        self.adaptador = AdaptadorSinteticoDeterminista(lambda orden, ahora: llegada)
        self.ejecutor = EjecutorDFS(self.orq, self.adaptador)
        self.preparar()
        r = self.ejecutor.ejecutar(self.evidencia, ahora_s=1.11)
        self.assertEqual(r.estado, EstadoEjecutor.BLOQUEADO)
        self.assertIn('no_coincide', r.detalle)
        self.assertNotIn('N0', self.orq.dfs.nodos)

    def test_integracion_sintetica_prepara_sigue_pasillo_y_confirma_con_evidencia_valida(self):
        geometria_n0 = geometria()
        orq = OrquestadorDFS()
        orq.registrar_raiz('N0', ('frente',), Centro(0.0, 0.0),
                           geometria_n0, tiempo_s=0.0)

        # El core recibe barridos y poses reproducibles. Sus comandos son
        # intenciones internas; este test no crea ROS ni publica velocidades.
        core = SeguimientoPasilloCore(
            mover=True, reloj=lambda: 0.0,
            estimador=lambda scan: ((0.0, 0.0, 1.8 - scan.x, 0.4, 0.4), None))
        posiciones = (0.0, 0.0, 0.0, 0.0, 0.0, 0.2, 0.4, 0.6, 0.8)
        for i, x in enumerate(posiciones, start=1):
            now = i * 0.05
            scan = SimpleNamespace(ranges=[1.0] * 360, x=x,
                                   angle_min=-math.pi,
                                   angle_increment=2 * math.pi / 360,
                                   range_min=0.05, range_max=8.0)
            q = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
            odom = SimpleNamespace(
                pose=SimpleNamespace(pose=SimpleNamespace(
                    position=SimpleNamespace(x=x, y=0.0), orientation=q)),
                twist=SimpleNamespace(twist=SimpleNamespace(
                    linear=SimpleNamespace(x=0.0),
                    angular=SimpleNamespace(z=0.0))))
            core.recibir_scan(scan, now)
            core.recibir_odom(odom, now)
            core.paso(now)

        self.assertEqual(core.estado, 'SEGUIR_PASILLO')
        self.assertAlmostEqual(core.info['avance_m'], 0.8)
        self.assertLessEqual(core.info['avance_m'], MAX_AVANCE)
        self.assertEqual(core.last_cmd, (0.030, 0.0))

        llegada = llegada_sintetica('N1', ('atras',), 'atras',
                                    Centro(0.8, 0.0), geometria(), 1.31)
        adaptador = AdaptadorSinteticoDeterminista(
            lambda orden, ahora: llegada if core.estado == 'SEGUIR_PASILLO'
            and core.info['avance_m'] <= MAX_AVANCE else None)
        ejecutor = EjecutorDFS(orq, adaptador)
        propuesta = orq.proponer(tiempo_s=1.25, limite_s=10.0)
        evidencia = EvidenciaPreparacion(
            'odom-sintetica', 'N0', ('frente',), 0.0, {'frente': 0.0},
            0.20, True, True, True, True)
        preparado = ejecutor.preparar(propuesta, evidencia, ahora_s=1.25)
        self.assertTrue(preparado.preparada, preparado.motivo)
        resultado = ejecutor.ejecutar(evidencia, ahora_s=1.26)

        self.assertEqual(resultado.estado, EstadoEjecutor.CONFIRMADO,
                         resultado.detalle)
        self.assertEqual(adaptador.ordenes, [propuesta.id_maniobra])
        self.assertEqual(orq.dfs.pila, ['N0', 'N1'])
        self.assertEqual(orq.supervisor.estado, 'libre')


if __name__ == '__main__':
    unittest.main()
