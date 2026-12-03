"""Pruebas puras; no requieren ROS ni Gazebo."""
import importlib.util
import math
from pathlib import Path
import unittest

FILE = Path(__file__).resolve().parents[1] / 'monitor_cierre_geometrico_n0_dfs.py'
spec = importlib.util.spec_from_file_location('monitor_cierre_geom', FILE)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)


class Scan:
    range_min = .12
    range_max = 3.5
    angle_min = 0.
    angle_increment = math.pi / 180.

    def __init__(self, *, frente=.566, izquierda=.4, derecha=.4, apertura=None, sin_datos=False):
        self.ranges = []
        for deg in range(360):
            rad = math.radians(deg)
            c, s = math.cos(rad), math.sin(rad)
            df = frente / c if c > 0 else math.inf
            di = izquierda / s if s > 0 else math.inf
            dd = derecha / (-s) if s < 0 else math.inf
            r = min(df, di, dd)
            if apertura == 'izquierda' and 65 <= deg <= 80:
                r = min(df, 2.8)
            if sin_datos and 25 <= deg <= 85:
                r = float('nan')
            self.ranges.append(float(r))


class PruebasCierreGeometrico(unittest.TestCase):
    def test_corredor_cerrado_candidato(self):
        r = m.diagnosticar(Scan())
        self.assertTrue(r['valido'], r)
        self.assertEqual(r['razon'], 'geometria_visible_compatible')
        for lado in ('izquierda', 'derecha'):
            self.assertGreaterEqual(r['lados'][lado]['compatible_lateral'], 8)
            self.assertGreaterEqual(r['lados'][lado]['compatible_frontal'], 2)

    def test_frente_fuera_umbral(self):
        self.assertFalse(m.diagnosticar(Scan(frente=.7))['valido'])

    def test_abertura_es_rechazo(self):
        r = m.diagnosticar(Scan(apertura='izquierda'))
        self.assertFalse(r['valido'])
        self.assertIn(r['razon'], ('indicio_de_discontinuidad', 'cobertura_insuficiente_izquierda'))

    def test_faltan_datos(self):
        self.assertFalse(m.diagnosticar(Scan(sin_datos=True))['valido'])

    def test_racha_solo_con_reposo_y_frescura(self):
        r = {'valido': True}
        self.assertEqual(m.actualizar(4, r, True, True), 5)
        self.assertEqual(m.actualizar(4, r, False, True), 0)
        self.assertEqual(m.actualizar(4, r, True, False), 0)
        self.assertEqual(m.actualizar(4, {'valido': False}, True, True), 0)


if __name__ == '__main__':
    unittest.main()
