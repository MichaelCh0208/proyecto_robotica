import importlib.util
import math
import sys
from pathlib import Path
import unittest

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE))
from estimador_paredes_n0_dfs import estimar_errores_paredes_detalle, estimar_errores_paredes
from test_estimador_paredes_n0_dfs import Barrido

spec = importlib.util.spec_from_file_location('seguidor_143e', BASE/'seguimiento_pasillo_n0_dfs.py')
seguidor = importlib.util.module_from_spec(spec)
spec.loader.exec_module(seguidor)

class TestInstrumentacionYRecuperacion(unittest.TestCase):
    def test_api_original_conservada(self):
        scan = Barrido()
        lectura, causa = estimar_errores_paredes_detalle(scan)
        self.assertIsNone(causa)
        self.assertEqual(lectura, estimar_errores_paredes(scan))

    def test_rechazo_pared_derecha(self):
        scan = Barrido()
        for angulo in range(270,316,5):
            scan.ranges[angulo] = math.inf
        lectura, causa = estimar_errores_paredes_detalle(scan)
        self.assertIsNone(lectura)
        self.assertEqual(causa, 'pared_derecha_pocos_puntos')

    def test_rechazo_frontal(self):
        scan = Barrido()
        for angulo in (358,359,0,1,2):
            scan.ranges[angulo] = math.inf
        lectura, causa = estimar_errores_paredes_detalle(scan)
        self.assertIsNone(lectura)
        self.assertEqual(causa, 'frente_sin_mediana_valida')

    def test_cinco_barridos_consecutivos(self):
        racha = 0
        for i in range(5):
            racha = seguidor.actualizar_racha_recuperacion(racha, True, True)
            self.assertEqual(racha, i+1)
        self.assertEqual(racha, seguidor.MUESTRAS)

    def test_barrido_invalido_reinicia_racha(self):
        self.assertEqual(seguidor.actualizar_racha_recuperacion(4, False, True), 0)

    def test_robot_aun_moviendose_reinicia_racha(self):
        self.assertEqual(seguidor.actualizar_racha_recuperacion(4, True, False), 0)

if __name__=='__main__': unittest.main()
