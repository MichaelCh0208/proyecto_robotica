import math
import sys
import unittest
from dataclasses import replace
from pathlib import Path

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE))

from confirmacion_geometrica import ObservacionCruce
from contrato_maniobras_dfs import (
    EstadoPreparacion,
    EvidenciaPreparacion,
    ManiobraRelativa,
    preparar_maniobra,
    rumbos_desde_salidas_relativas,
    traducir_orientaciones,
)
from gestion_fallos import Dictamen
from orquestador_dfs import OrquestadorDFS, ResultadoOrquestacion
from reconocimiento_espacial import Centro


CARDINALES = (0.0, math.pi / 2, math.pi, -math.pi / 2)


def observacion(yaw=0.0):
    return ObservacionCruce(yaw, frente=True, izquierda=True, atras=True, derecha=True)


class TestTraduccionOrientaciones(unittest.TestCase):
    def test_16_combinaciones_cardinales(self):
        esperadas = {
            0: ManiobraRelativa.FRENTE,
            1: ManiobraRelativa.IZQUIERDA,
            2: ManiobraRelativa.RETORNO,
            3: ManiobraRelativa.DERECHA,
        }
        for i, actual in enumerate(CARDINALES):
            for j, objetivo in enumerate(CARDINALES):
                with self.subTest(actual=i, objetivo=j):
                    _, relativa = traducir_orientaciones(actual, objetivo)
                    self.assertEqual(relativa, esperadas[(j-i) % 4])

    def test_giros_0_mas90_menos90_y_180(self):
        casos = (
            (0.0, 0.0, ManiobraRelativa.FRENTE),
            (0.0, math.pi/2, ManiobraRelativa.IZQUIERDA),
            (0.0, -math.pi/2, ManiobraRelativa.DERECHA),
            (0.0, math.pi, ManiobraRelativa.RETORNO),
        )
        for actual, objetivo, esperado in casos:
            with self.subTest(objetivo=objetivo):
                delta, relativa = traducir_orientaciones(actual, objetivo)
                self.assertAlmostEqual(delta, objetivo)
                self.assertEqual(relativa, esperado)

    def test_normaliza_cruce_de_mas_menos_pi(self):
        delta, relativa = traducir_orientaciones(math.radians(179), math.radians(-179))
        self.assertAlmostEqual(delta, math.radians(2))
        self.assertEqual(relativa, ManiobraRelativa.FRENTE)

    def test_normaliza_angulos_multiples_de_vuelta(self):
        delta, relativa = traducir_orientaciones(4*math.pi, 4*math.pi + math.pi/2)
        self.assertAlmostEqual(delta, math.pi/2)
        self.assertEqual(relativa, ManiobraRelativa.IZQUIERDA)

    def test_rechaza_orientacion_ambigua(self):
        for angulo in (math.pi/4, 3*math.pi/4, -math.pi/4):
            with self.subTest(angulo=angulo), self.assertRaisesRegex(ValueError, 'ambigua'):
                traducir_orientaciones(0.0, angulo)

    def test_rechaza_angulos_no_finitos_y_bool(self):
        for angulo in (float('nan'), float('inf'), -float('inf'), True):
            with self.subTest(angulo=angulo), self.assertRaises(ValueError):
                traducir_orientaciones(0.0, angulo)

    def test_etiquetas_relativas_usan_convencion_existente(self):
        rumbos = rumbos_desde_salidas_relativas(
            0.0, ('frente', 'izquierda', 'atras', 'derecha'))
        self.assertAlmostEqual(rumbos['frente'], 0.0)
        self.assertAlmostEqual(rumbos['izquierda'], math.pi/2)
        self.assertAlmostEqual(abs(rumbos['atras']), math.pi)
        self.assertAlmostEqual(rumbos['derecha'], -math.pi/2)

    def test_etiqueta_dfs_opaca_no_se_interpreta_por_nombre(self):
        with self.assertRaisesRegex(ValueError, 'no_es_direccion_relativa'):
            rumbos_desde_salidas_relativas(0.0, ('norte',))


class TestPreparacionManiobra(unittest.TestCase):
    def setUp(self):
        self.o = OrquestadorDFS()
        self.o.registrar_raiz('A', ('frente', 'izquierda', 'atras', 'derecha'),
                              Centro(0.0, 0.0), observacion(), tiempo_s=0.0)
        self.resultado = self.o.proponer(tiempo_s=1.0, limite_s=20.0)
        self.propuesta = self.resultado.propuesta
        self.reserva = self.o.supervisor.estado_actual()
        self.evidencia = EvidenciaPreparacion(
            sesion_odom='sesion-a', nodo_actual='A',
            salidas_disponibles=('frente', 'izquierda', 'atras', 'derecha'),
            rumbo_actual_rad=0.0,
            rumbos_salidas_rad=rumbos_desde_salidas_relativas(
                0.0, ('frente', 'izquierda', 'atras', 'derecha')),
            instante_pose_s=1.5, pose_vigente=True, scan_vigente=True,
            geometria_valida=True, robot_detenido=True)

    def snapshot_dfs(self):
        return (list(self.o.dfs.pila), self.o.dfs.pendiente,
                {k: set(v.usadas) for k, v in self.o.dfs.nodos.items()})

    def preparar(self, **cambios):
        evidencia = replace(self.evidencia, **cambios) if cambios else self.evidencia
        return preparar_maniobra(self.resultado, self.reserva, evidencia, ahora_s=2.0)

    def test_prepara_orden_sin_autorizar_movimiento(self):
        antes = self.snapshot_dfs()
        r = self.preparar()
        self.assertTrue(r.preparada, r.motivo)
        self.assertEqual(r.estado, EstadoPreparacion.PREPARADA)
        self.assertEqual(r.orden.id_maniobra, self.propuesta.id_maniobra)
        self.assertEqual(r.orden.nodo_origen, 'A')
        self.assertEqual(r.orden.salida_dfs, 'frente')
        self.assertEqual(r.orden.maniobra_relativa, ManiobraRelativa.FRENTE)
        self.assertFalse(r.autoriza_movimiento)
        self.assertFalse(r.orden.autoriza_movimiento)
        self.assertEqual(self.snapshot_dfs(), antes)

    def test_salida_con_etiqueta_opaca_requiere_rumbo_explicito(self):
        o = OrquestadorDFS()
        o.registrar_raiz('X', ('a_B',), Centro(0, 0), observacion(), tiempo_s=0)
        resultado = o.proponer(tiempo_s=1, limite_s=20)
        evidencia = replace(self.evidencia, nodo_actual='X',
            salidas_disponibles=('a_B',), rumbos_salidas_rad={'a_B': math.pi/2})
        r = preparar_maniobra(resultado, o.supervisor.estado_actual(), evidencia, ahora_s=2)
        self.assertTrue(r.preparada, r.motivo)
        self.assertEqual(r.orden.maniobra_relativa, ManiobraRelativa.IZQUIERDA)

    def test_reserva_expirada_rechazada_sin_mutacion_dfs(self):
        antes = self.snapshot_dfs()
        r = preparar_maniobra(self.resultado, self.reserva, self.evidencia, ahora_s=21.0)
        self.assertEqual((r.estado, r.motivo),
                         (EstadoPreparacion.RECHAZADA, 'reserva_expirada'))
        self.assertEqual(self.snapshot_dfs(), antes)

    def test_reserva_ausente_o_incompatible_rechazada(self):
        libre = Dictamen('libre', 'ninguna', 'sin reserva', None)
        self.assertEqual(preparar_maniobra(self.resultado, libre, self.evidencia,
                                           ahora_s=2).motivo,
                         'reserva_inexistente_o_incompatible')
        otra = replace(self.reserva, id_maniobra='otro')
        self.assertEqual(preparar_maniobra(self.resultado, otra, self.evidencia,
                                           ahora_s=2).motivo,
                         'reserva_inexistente_o_incompatible')

    def test_rechaza_plazo_de_reserva_ausente(self):
        reserva = replace(self.reserva, limite_s=None)
        self.assertEqual(preparar_maniobra(self.resultado, reserva, self.evidencia,
                                           ahora_s=2).motivo,
                         'plazo_reserva_invalido')

    def test_rechaza_propuesta_ausente_o_id_inconsistente(self):
        final = ResultadoOrquestacion('completado', 'ninguna', 'fin')
        self.assertEqual(preparar_maniobra(final, self.reserva, self.evidencia,
                                           ahora_s=2).motivo,
                         'propuesta_dfs_ausente_o_invalida')
        mal = replace(self.resultado, id_maniobra='otro')
        self.assertEqual(preparar_maniobra(mal, self.reserva, self.evidencia,
                                           ahora_s=2).motivo,
                         'identificador_o_tipo_de_propuesta_invalido')

    def test_rechaza_nodo_actual_distinto_del_origen(self):
        self.assertEqual(self.preparar(nodo_actual='B').motivo,
                         'nodo_origen_incompatible')

    def test_rechaza_salida_no_disponible_o_sin_rumbo(self):
        self.assertEqual(self.preparar(salidas_disponibles=('izquierda',)).motivo,
                         'salida_no_disponible')
        ev = replace(self.evidencia, rumbos_salidas_rad={})
        self.assertEqual(preparar_maniobra(self.resultado, self.reserva, ev,
                                           ahora_s=2).motivo,
                         'rumbo_de_salida_ausente')

    def test_rechaza_evidencia_insuficiente(self):
        for campo, valor, motivo in (
            ('pose_vigente', False, 'pose_ausente_o_desactualizada'),
            ('scan_vigente', False, 'scan_ausente_o_desactualizado'),
            ('geometria_valida', False, 'geometria_no_validada'),
            ('robot_detenido', False, 'robot_no_confirmado_en_reposo'),
            ('maniobra_incompatible_activa', True, 'otra_maniobra_activa'),
        ):
            with self.subTest(campo=campo):
                self.assertEqual(self.preparar(**{campo: valor}).motivo, motivo)

    def test_rechaza_pose_futura_o_rumbo_no_finito(self):
        self.assertEqual(self.preparar(instante_pose_s=2.1).motivo, 'pose_futura')
        self.assertEqual(self.preparar(rumbo_actual_rad=float('nan')).motivo,
                         'pose_invalida')

    def test_preparar_no_confirma_llegada(self):
        antes = self.snapshot_dfs()
        self.assertTrue(self.preparar().preparada)
        with self.assertRaises(RuntimeError):
            self.o.confirmar_llegada(
                self.propuesta.id_maniobra, 'B', ('atras',), 'atras',
                Centro(1, 0), observacion(), tiempo_s=3,
                controlador_confirma_llegada=False,
                robot_detenido_confirmado=True)
        self.assertEqual(self.snapshot_dfs(), antes)
        self.assertEqual(self.o.supervisor.estado, 'en_curso')


if __name__ == '__main__':
    unittest.main()
