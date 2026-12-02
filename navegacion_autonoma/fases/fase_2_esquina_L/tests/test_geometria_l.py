import math
import os
import sys
import unittest
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'navegacion_autonoma'))
from geometria_l import (
    distancia_a_segmento, distancia_minima_mapa, distancia_minima_puntos_lidar,
    estimacion_inicio, pertenece_a_pasillos, transformar_desplazamiento,
    velocidad_de_giro_relativo, velocidad_angular, wrap,
)


class GeometriaIntegracion(unittest.TestCase):
    def test_distancia_a_segmento_proyectado(self):
        self.assertAlmostEqual(distancia_a_segmento((2,1), (0,0), (1,0)), math.sqrt(2), 9)
        self.assertAlmostEqual(distancia_a_segmento((0.5,0.4),(0,0),(1,0)),0.4,9)

    def test_posicion_de_giro_verificada(self):
        self.assertAlmostEqual(distancia_minima_mapa((2.5434,0.001824)),0.401824,6)
        self.assertTrue(pertenece_a_pasillos((2.5434,0.001824)))

    def test_corredor_nuevo(self):
        self.assertTrue(pertenece_a_pasillos((2.59,1.28)))
        self.assertAlmostEqual(distancia_minima_mapa((2.6,2.54)),0.4,7)
        self.assertFalse(pertenece_a_pasillos((1.0,1.0)))

    def test_estimacion_inicio_con_offset_lidar(self):
        x,y=estimacion_inicio(3.035,0.40,0.0)
        self.assertAlmostEqual(x,0,9)
        self.assertAlmostEqual(y,0,9)
        x,y=estimacion_inicio(1.135,0.40,0.0)
        self.assertAlmostEqual(x,1.9,9)

    def test_rumbo_y_giro(self):
        target,w=velocidad_angular(-0.025,-math.radians(1.5))
        self.assertLess(target,0)
        self.assertLess(w,0)
        self.assertEqual(velocidad_de_giro_relativo(0)[0],0.30)
        self.assertEqual(velocidad_de_giro_relativo(math.radians(85))[0],0.10)
        self.assertEqual(velocidad_de_giro_relativo(math.radians(89.2)),(0.0,True))
        self.assertAlmostEqual(wrap(3*math.pi),-math.pi)

    def test_mapa_desplazamiento(self):
        p=transformar_desplazamiento((1.0,2.0),(0,0),math.pi/2,(1.0,0.0))
        self.assertAlmostEqual(p[0],1.)
        self.assertAlmostEqual(p[1],3.)

    def test_lidar_respecto_centro(self):
        scan=SimpleNamespace(
            ranges=[0.4,0.5],range_min=0.05,range_max=3.5,
            angle_min=math.pi/2,angle_increment=math.pi)
        d=distancia_minima_puntos_lidar(scan)
        self.assertAlmostEqual(d,math.sqrt(0.4**2+0.035**2))

if __name__=='__main__':
    unittest.main()
