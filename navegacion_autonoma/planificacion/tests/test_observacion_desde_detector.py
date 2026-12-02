import math
import pathlib
import sys
import unittest
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from observacion_desde_detector import (
    EvidenciaCruce, observacion_desde_detector, observacion_parcial)
from confirmacion_geometrica import comparar_cruces


def evidencia(**cambios):
    valores = dict(yaw=0.0, cruce_confirmado=True,
                   apertura_izquierda_confirmada=True,
                   apertura_derecha_confirmada=True,
                   frente_continuo_confirmado=True,
                   regreso_transitado_confirmado=True)
    valores.update(cambios)
    return EvidenciaCruce(**valores)


class TestPuenteDetector(unittest.TestCase):
    def test_cruce_confirmado_entrega_cuatro_salidas(self):
        obs = observacion_desde_detector(evidencia())
        self.assertEqual(obs.salidas(), (True, True, True, True))

    def test_confirmacion_global_pendiente_no_publica_observacion(self):
        self.assertIsNone(observacion_desde_detector(evidencia(cruce_confirmado=False)))

    def test_no_suplanta_confirmacion_lateral(self):
        self.assertIsNone(observacion_desde_detector(
            evidencia(apertura_derecha_confirmada=False)))

    def test_no_suplanta_continuidad_frontal(self):
        self.assertIsNone(observacion_desde_detector(
            evidencia(frente_continuo_confirmado=False)))

    def test_pase_atras_desconocido_no_se_considera_cerrado(self):
        obs = observacion_desde_detector(
            evidencia(regreso_transitado_confirmado=False))
        self.assertIsNone(obs.atras)
        self.assertTrue(obs.frente)

    def test_contradiccion_frontal(self):
        with self.assertRaises(ValueError):
            observacion_desde_detector(evidencia(pared_frontal_confirmada=True))

    def test_observacion_parcial_distingue_cerrado_de_desconocido(self):
        obs = observacion_parcial(yaw=0, frente_abierto=False,
                                 izquierda_abierta=True)
        self.assertFalse(obs.frente)
        self.assertIsNone(obs.derecha)

    def test_observaciones_dos_rumbos_son_compatibles(self):
        ida = observacion_desde_detector(evidencia(yaw=0))
        regreso = observacion_desde_detector(evidencia(yaw=math.pi))
        self.assertEqual(comparar_cruces(ida, regreso).estado, 'compatible')

    def test_no_confundir_t_con_cruce(self):
        t = observacion_parcial(yaw=0, frente_abierto=False,
                                izquierda_abierta=True, derecha_abierta=True,
                                atras_abierto=True)
        cruce = observacion_desde_detector(evidencia())
        self.assertEqual(comparar_cruces(t, cruce).estado, 'incompatible')


if __name__ == '__main__':
    unittest.main()
