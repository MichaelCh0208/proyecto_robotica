import importlib.util
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE))
from monitor_cierre_pasivo_n0_dfs import VerificadorPasivo
from test_estimador_paredes_n0_dfs import Barrido


class TestMonitorPasivo(unittest.TestCase):
    def setUp(self):
        self.m = VerificadorPasivo()
        self.t = 100.0

    def odom(self, v=0, w=0):
        self.t += .025
        self.m.registrar_odom((0.0, 0.0, 0.0), v, w, self.t)

    def scan(self, lectura=None):
        self.t += .025
        s = Barrido()
        if lectura is not None:
            # Sustituimos la estimación, no la comprobación bruta de proximidad.
            with patch('monitor_cierre_pasivo_n0_dfs.estimar_errores_paredes_detalle', return_value=(lectura, None)):
                self.m.registrar_scan(s, self.t)
        else:
            self.m.registrar_scan(s, self.t)

    def test_cinco_barridos_y_odom_compatibles(self):
        for _ in range(5):
            self.odom()
            self.scan((0, 0, .575, .4, .4))
        self.assertTrue(self.m.veredicto(self.t))
        self.assertEqual(self.m.resultado(self.t)['estado'], 'condiciones_pasivas_compatibles')

    def test_no_contar_odom_repetida(self):
        self.odom()
        for _ in range(5):
            self.scan((0, 0, .575, .4, .4))
        self.assertFalse(self.m.veredicto(self.t))
        self.assertEqual(self.m.racha_reposo, 1)

    def test_frente_superior_a_058_reinicia(self):
        for _ in range(4):
            self.odom(); self.scan((0, 0, .575, .4, .4))
        self.odom(); self.scan((0, 0, .581, .4, .4))
        self.assertFalse(self.m.veredicto(self.t))
        self.assertEqual(self.m.racha_frontal, 0)

    def test_no_exige_055_una_vez_detenido(self):
        for _ in range(5):
            self.odom(); self.scan((0, 0, .579, .4, .4))
        self.assertTrue(self.m.veredicto(self.t))
        self.assertFalse(self.m.resultado(self.t)['ejecuto_estado_PARADA_CIERRE'])

    def test_movimiento_resetea_ambas_rachas(self):
        for _ in range(4):
            self.odom(); self.scan((0, 0, .575, .4, .4))
        self.odom(v=0.02)
        self.assertEqual(self.m.racha_frontal, 0)
        self.assertEqual(self.m.racha_reposo, 0)

    def test_lectura_geometrica_invalida_reinicia(self):
        for _ in range(4):
            self.odom(); self.scan((0, 0, .575, .4, .4))
        self.odom()
        with patch('monitor_cierre_pasivo_n0_dfs.estimar_errores_paredes_detalle', return_value=(None, 'desacuerdo_angular_paredes')):
            self.m.registrar_scan(Barrido(), self.t+.025)
        self.assertEqual(self.m.racha_frontal, 0)

    def test_datos_obsoletos_no_confirman(self):
        for _ in range(5):
            self.odom(); self.scan((0, 0, .575, .4, .4))
        self.assertFalse(self.m.veredicto(self.t+1.0))

    def test_sin_odom_no_confirma(self):
        self.scan((0, 0, .575, .4, .4))
        self.assertEqual(self.m.racha_frontal, 0)
        self.assertFalse(self.m.veredicto(self.t))

    def test_sin_publicacion_ni_dfs(self):
        self.odom(); self.scan((0,0,.575,.4,.4))
        r = self.m.resultado(self.t)
        self.assertFalse(r['publica_cmd_vel'])
        self.assertFalse(r['registra_nodo_dfs'])
        self.assertFalse(r['registra_arista_dfs'])


if __name__ == '__main__':
    unittest.main()
