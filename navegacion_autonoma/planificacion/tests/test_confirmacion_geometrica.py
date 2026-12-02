"""Ejecutar: python3 -m unittest discover -s navegacion_autonoma/planificacion/tests -v"""
import math
import pathlib
import sys
import unittest
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from confirmacion_geometrica import ObservacionCruce, comparar_cruces, candidatos_geometricos


class TestGeometria(unittest.TestCase):
    def test_cruce_identico_mismo_rumbo(self):
        a = ObservacionCruce(0, True, True, True, True)
        self.assertEqual(comparar_cruces(a, a).estado, 'compatible')

    def test_mismo_T_al_regresar_180(self):
        a = ObservacionCruce(0, frente=False, izquierda=True, atras=True, derecha=True)
        b = ObservacionCruce(math.pi, frente=True, izquierda=True, atras=False, derecha=True)
        resultado = comparar_cruces(a, b)
        self.assertEqual(resultado.estado, 'compatible')
        self.assertEqual(resultado.coincidencias, 4)

    def test_mismo_T_giro_90_izquierda(self):
        a = ObservacionCruce(0, frente=False, izquierda=True, atras=True, derecha=True)
        # Frente de b = izquierda de a; izquierda de b = atrás de a,
        # atrás de b = derecha de a; derecha de b = frente de a.
        b = ObservacionCruce(math.pi/2, frente=True, izquierda=True, atras=True, derecha=False)
        self.assertEqual(comparar_cruces(a, b).estado, 'compatible')

    def test_T_diferente_de_cruce(self):
        a = ObservacionCruce(0, False, True, True, True)
        b = ObservacionCruce(0, True, True, True, True)
        self.assertEqual(comparar_cruces(a, b).estado, 'incompatible')

    def test_datos_parciales_no_son_paredes(self):
        a = ObservacionCruce(0, True, True, None, None)
        b = ObservacionCruce(0, True, True, None, None)
        self.assertEqual(comparar_cruces(a, b).estado, 'indeterminado')

    def test_error_angular_no_ortogonal(self):
        a = ObservacionCruce(0, True, True, True, True)
        b = ObservacionCruce(math.radians(28), True, True, True, True)
        self.assertEqual(comparar_cruces(a, b).estado, 'indeterminado')

    def test_ruido_angular_admisible(self):
        a = ObservacionCruce(math.radians(2), True, True, True, True)
        b = ObservacionCruce(math.radians(94), True, True, True, True)
        self.assertEqual(comparar_cruces(a, b).estado, 'compatible')

    def test_varios_cruces_identicos_son_ambiguos(self):
        a = ObservacionCruce(0, True, True, True, True)
        estado, candidatos = candidatos_geometricos({'A': a, 'B': a}, a)
        self.assertEqual((estado, candidatos), ('ambiguo', ('A', 'B')))

    def test_validar_entrada(self):
        with self.assertRaises(TypeError):
            ObservacionCruce(0, frente=1)
        with self.assertRaises(ValueError):
            ObservacionCruce(float('nan'))


if __name__ == '__main__':
    unittest.main()
