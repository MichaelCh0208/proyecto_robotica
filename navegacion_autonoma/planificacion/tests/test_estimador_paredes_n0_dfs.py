import math
import sys
from pathlib import Path
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from estimador_paredes_n0_dfs import estimar_errores_paredes, _pared, IZQUIERDA, DERECHA

class Barrido:
    angle_min = 0.0
    angle_increment = math.pi/180
    range_min = 0.12
    range_max = 3.5
    def __init__(self, m=0., b_i=.40, b_d=-.40, huecos=False):
        self.ranges = [math.inf]*360
        for indice in range(360):
            t = math.radians(indice)
            if indice in list(range(45,91,5)) or indice in list(range(270,316,5)):
                b = b_i if indice < 180 else b_d
                den = math.sin(t)-m*math.cos(t)
                if den:
                    r = b/den
                    if 0.12 <= r <= 3.5:
                        self.ranges[indice] = r
        for a in (88,89,90,91,92,268,269,270,271,272):
            t=math.radians(a)
            b=b_i if a<180 else b_d
            den=math.sin(t)-m*math.cos(t)
            if den:
                r=b/den
                if .12 <= r <= 3.5:self.ranges[a]=r
        for a in (358,359,0,1,2):self.ranges[a]=2.
        if huecos:
            for a in (100,110,120,135,225,240,250,260):
                self.ranges[a] = 1.7

class EstimadorTest(unittest.TestCase):
    def test_cruce_abierto_detras(self):
        e=estimar_errores_paredes(Barrido(huecos=True))
        self.assertIsNotNone(e)
        self.assertAlmostEqual(e[0],0,places=3)
        self.assertAlmostEqual(e[1],0,places=3)
    def test_paredes_inclinadas(self):
        for grados in (-7., 7.):
            m=math.tan(math.radians(grados))
            e=estimar_errores_paredes(Barrido(m=m))
            self.assertIsNotNone(e)
            self.assertAlmostEqual(math.degrees(e[1]),-grados,places=3)
    def test_paredes_con_distinta_inclinacion_rechaza(self):
        s=Barrido()
        otro=Barrido(m=math.tan(math.radians(10)))
        for a in list(DERECHA)+[268,269,270,271,272]:s.ranges[a]=otro.ranges[a]
        self.assertIsNone(estimar_errores_paredes(s))
    def test_falta_pared(self):
        s=Barrido()
        for a in DERECHA:s.ranges[a]=math.inf
        self.assertIsNone(estimar_errores_paredes(s))
    def test_superficie_frontal_invalida(self):
        s=Barrido()
        for a in (358,359,0,1,2):s.ranges[a]=math.inf
        self.assertIsNone(estimar_errores_paredes(s))
    def test_separacion_lateral_pequena(self):
        self.assertIsNone(estimar_errores_paredes(Barrido(b_i=.15,b_d=-.65)))
    def test_angulos_excesivos(self):
        self.assertIsNone(estimar_errores_paredes(Barrido(m=math.tan(math.radians(22)))))
    def test_pocos_puntos(self):
        s=Barrido()
        for a in list(IZQUIERDA)[:5]:s.ranges[a]=math.inf
        self.assertIsNone(estimar_errores_paredes(s))
    def test_lidar_con_residuo_anomalo(self):
        s=Barrido()
        s.ranges[65]=.9
        # la muestra anomala queda fuera del rango y se descarta; suficientes rayos restantes
        self.assertIsNotNone(estimar_errores_paredes(s))

if __name__=='__main__':unittest.main()
