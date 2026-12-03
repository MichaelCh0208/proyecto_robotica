import importlib.util
import math
from pathlib import Path
import unittest

PATH=Path(__file__).resolve().parents[1]/'salida_frontal_n0_dfs.py'
import sys
sys.path.insert(0,str(PATH.parent))
spec=importlib.util.spec_from_file_location('salida_frontal_n0_dfs',PATH)
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)

class SalidaFrontal(unittest.TestCase):
    def test_proyeccion(self):
        self.assertEqual(m.proyeccion((0,0),(1,0),0),(1,0))
    def test_proyeccion_90(self):
        a,b=m.proyeccion((0,0),(0,1),math.pi/2)
        self.assertAlmostEqual(a,1);self.assertAlmostEqual(b,0)
    def test_seguridad_basica(self):
        a,b,c=m.evaluar_seguridad((0,0),(.1,0,0),0,2,.4)
        self.assertAlmostEqual(a,.1)
    def test_bloqueo_frontal(self):
        with self.assertRaises(ValueError):m.evaluar_seguridad((0,0),(.1,0,0),0,.44,.4)
    def test_bloqueo_lateral(self):
        with self.assertRaises(ValueError):m.evaluar_seguridad((0,0),(.1,.07,0),0,2,.4)
    def test_bloqueo_angular(self):
        with self.assertRaises(ValueError):m.evaluar_seguridad((0,0),(.1,0,.2),0,2,.4)
    def test_bloqueo_distancia_max(self):
        with self.assertRaises(ValueError):m.evaluar_seguridad((0,0),(.8,0,0),0,2,.4)
    def test_bloqueo_proximidad(self):
        with self.assertRaises(ValueError):m.evaluar_seguridad((0,0),(.1,0,0),0,2,.19)
    def test_bloqueo_infinito_coord(self):
        with self.assertRaises(ValueError):m.evaluar_seguridad((0,0),(float('inf'),0,0),0,2,.4)
    def test_frente_inf_admitido(self):
        self.assertAlmostEqual(m.evaluar_seguridad((0,0),(.1,0,0),0,float('inf'),.4)[0],.1)
    def test_racha_se_resetea(self):
        self.assertEqual(m.actualizar_racha(4,True,False,True),0)
    def test_racha_no_se_duplica_sin_scan(self):
        self.assertEqual(m.actualizar_racha(4,False,True,True),4)
    def test_racha_coherente(self):
        self.assertEqual(m.actualizar_racha(4,True,True,True),5)
    def test_racha_incoherente(self):
        self.assertEqual(m.actualizar_racha(4,True,True,False),0)
    def test_comando_acotado(self):
        v,w=m.comando_entrada(.05,.15)
        self.assertEqual(v,.013);self.assertLessEqual(abs(w),.1)

if __name__=='__main__':unittest.main()
