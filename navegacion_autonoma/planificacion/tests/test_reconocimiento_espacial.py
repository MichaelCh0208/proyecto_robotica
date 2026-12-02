"""Pruebas sintéticas sin ROS para asociación espacial DFS."""
import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from confirmacion_geometrica import ObservacionCruce
from reconocimiento_espacial import Centro, ReconocedorEspacial


class TestReconocimientoEspacial(unittest.TestCase):
    def setUp(self):
        self.r = ReconocedorEspacial(0.10)
        self.cruce = ObservacionCruce(0, True, True, True, True)
        self.t = ObservacionCruce(0, False, True, True, True)
        self.r.registrar('A', Centro(2, 3), self.cruce)

    def test_coincide_dentro_radio(self):
        resultado = self.r.asociar(Centro(2.04, 2.97), self.cruce)
        self.assertEqual((resultado.estado, resultado.id_nodo), ('conocido', 'A'))

    def test_comparar_tras_giro_180(self):
        resultado = self.r.asociar(Centro(2.03, 3), ObservacionCruce(math.pi, True, True, True, True))
        self.assertEqual(resultado.estado, 'conocido')

    def test_nuevo_fuera_de_toda_envolvente(self):
        resultado = self.r.asociar(Centro(5, 5), self.cruce)
        self.assertEqual(resultado.estado, 'nuevo_candidato')
        self.assertIsNone(resultado.id_nodo)
        self.assertEqual(len(self.r.nodos), 1)

    def test_no_reetiquetar_si_geometria_contradice(self):
        resultado = self.r.asociar(Centro(2.02, 3), self.t)
        self.assertEqual(resultado.estado, 'incompatible')
        self.assertIsNone(resultado.id_nodo)

    def test_observacion_parcial_no_es_cerrada(self):
        parcial = ObservacionCruce(0, True, None, True, None)
        resultado = self.r.asociar(Centro(2, 3), parcial)
        self.assertEqual(resultado.estado, 'indeterminado')

    def test_nodo_esperado_fuera_del_radio(self):
        resultado = self.r.asociar(Centro(3, 3), self.cruce, nodo_esperado='A')
        self.assertEqual(resultado.estado, 'indeterminado')

    def test_historial_resuelve_varios_centros_proximos(self):
        # Dos regiones de radio 0.10 pueden solaparse sin tener centros a <= 0.10.
        self.r.registrar('B', Centro(2.15, 3), self.cruce)
        nuevo = Centro(2.075, 3)
        self.assertEqual(self.r.asociar(nuevo, self.cruce).estado, 'ambiguo')
        resultado = self.r.asociar(nuevo, self.cruce, nodo_esperado='B')
        self.assertEqual((resultado.estado, resultado.id_nodo), ('conocido', 'B'))

    def test_historial_no_fuerza_geometria_contradictoria(self):
        resultado = self.r.asociar(Centro(2.02, 3), self.t, nodo_esperado='A')
        self.assertEqual(resultado.estado, 'incompatible')

    def test_historial_no_fuerza_fuera_del_radio_con_otro_cercano(self):
        self.r.registrar('B', Centro(4, 3), self.cruce)
        resultado = self.r.asociar(Centro(4, 3), self.cruce, nodo_esperado='A')
        self.assertEqual(resultado.estado, 'indeterminado')
        self.assertIsNone(resultado.id_nodo)

    def test_no_duplicar_registro_dentro_de_envolvente(self):
        with self.assertRaises(ValueError):
            self.r.registrar('B', Centro(2.02, 3), self.cruce)

    def test_rechazar_id_duplicado(self):
        with self.assertRaises(ValueError):
            self.r.registrar('A', Centro(8, 8), self.cruce)

    def test_radio_invalido(self):
        with self.assertRaises(ValueError):
            ReconocedorEspacial(float('nan'))
        with self.assertRaises(ValueError):
            ReconocedorEspacial(-1)

    def test_coordenadas_invalidas(self):
        with self.assertRaises(ValueError):
            Centro(float('inf'), 3)

    def test_no_corregir_registros_al_asociar(self):
        original = self.r.nodos
        self.r.asociar(Centro(2.04, 3), self.cruce)
        self.assertEqual(original, self.r.nodos)


if __name__ == '__main__':
    unittest.main()
