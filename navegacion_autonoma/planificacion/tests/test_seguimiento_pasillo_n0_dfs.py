import importlib.util
import math
from pathlib import Path
import unittest

RUTA = Path(__file__).resolve().parents[1] / 'seguimiento_pasillo_n0_dfs.py'
spec = importlib.util.spec_from_file_location('seguidor_p14', RUTA)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

class TestSeguimientoN0(unittest.TestCase):
    def setUp(self):
        self.lectura = (.0, .0, 2., .4, .4)
        self.p0 = (0., 0., 0.)
    def test_pasillo_valido(self):
        self.assertAlmostEqual(m.evaluar_medicion(self.lectura, (.1,0.,0.), self.p0)['avance_m'], .1)
    def test_pared_faltante(self):
        with self.assertRaises(ValueError): m.evaluar_medicion(None, self.p0, self.p0)
    def test_datos_infinitos(self):
        with self.assertRaises(ValueError): m.evaluar_medicion((0,0,math.inf,.4,.4), self.p0, self.p0)
    def test_lateral_inseguro(self):
        with self.assertRaises(ValueError): m.evaluar_medicion((0,0,2,.1,.7), self.p0, self.p0)
    def test_avance_excesivo(self):
        with self.assertRaises(ValueError): m.evaluar_medicion(self.lectura, (2.21,0,0), self.p0)
    def test_deriva_excesiva(self):
        with self.assertRaises(ValueError): m.evaluar_medicion(self.lectura, (.5,.13,0), self.p0)
    def test_yaw_excesivo(self):
        with self.assertRaises(ValueError): m.evaluar_medicion(self.lectura, (.5,0,.3), self.p0)
    def test_paredes_incompatibles(self):
        with self.assertRaises(ValueError): m.evaluar_medicion((0,0,2,.8,.8), self.p0, self.p0)
    def test_control_recto(self):
        v,w,c=m.comando_control(0,0,2,.4,.4,False)
        self.assertEqual(w,0);self.assertEqual(v,m.V_AVANCE)
    def test_control_corrige(self):
        v,w,c=m.comando_control(.02,0,2,.4,.4,False)
        self.assertTrue(c);self.assertGreater(w,0)
    def test_velocidad_precaucion(self):
        v,w,c=m.comando_control(0,0,.8,.4,.4,False)
        self.assertEqual(v,m.V_PRECAUCION)
    def test_giro_saturado(self):
        v,w,c=m.comando_control(.09,-.3,1,.4,.4,True)
        self.assertLessEqual(w,m.W_MAX)
    def test_proyeccion_girada(self):
        avance,lat=m.desplazamiento_local((0,0),(0,1),math.pi/2)
        self.assertAlmostEqual(avance,1)
        self.assertAlmostEqual(lat,0,places=7)

if __name__=='__main__': unittest.main()
