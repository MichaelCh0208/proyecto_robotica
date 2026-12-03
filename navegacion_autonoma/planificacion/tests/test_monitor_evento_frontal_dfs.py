import unittest
import importlib.util
from pathlib import Path

source = Path(__file__).resolve().parents[1] / 'monitor_evento_frontal_dfs.py'
spec = importlib.util.spec_from_file_location('monitor_evento_frontal_dfs', source)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)

class TestDetectorFrontal(unittest.TestCase):
    def test_frente_0_y_envuelto_360(self):
        self.assertEqual(mod.minimo_sector_frontal([.4, 2, 2, 2, .3],0, 3.141592653589793/2,3.5, .3), .3)
    def test_lateral_no_es_frente(self):
        self.assertIsNone(mod.minimo_sector_frontal([float('inf'), .2, 2, .3],0, 3.141592653589793/2,3.5,.3))
    def test_infinito_no_es_pared(self):
        self.assertIsNone(mod.minimo_sector_frontal([float('inf')],0,.01,3.5,.3))
    def test_racha(self):
        e=mod.EvidenciaFrontal(.5,3)
        self.assertFalse(e.actualizar(.4));self.assertFalse(e.actualizar(.4));self.assertTrue(e.actualizar(.4))
    def test_racha_se_reinicia(self):
        e=mod.EvidenciaFrontal(.5,3)
        e.actualizar(.3);e.actualizar(None)
        self.assertEqual(e.racha,0)
    def test_invalid(self):
        with self.assertRaises(ValueError): mod.EvidenciaFrontal(-1,3)

if __name__=='__main__': unittest.main()
