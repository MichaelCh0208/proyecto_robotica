import sys,unittest,math
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from precheck_salida_n0_dfs import evaluar,PrecheckError

class TestPrecheck(unittest.TestCase):
    def setUp(self):
        self.p={'sesion_odom':'laberinto-004','centro':{'x':2.1,'y':0},'pose_llegada':{'yaw':0}}
        self.o=[{'marca':float(i),'x':2.1,'y':0,'yaw':0.,'v':0.,'w':0.} for i in range(1,6)]
        self.s=[{'marca':float(i),'frontal':[1.2]*25,'range_max':3.5} for i in range(1,6)]
    def checkbad(self):
        with self.assertRaises(PrecheckError):evaluar(self.p,self.o,self.s)
    def test_valido_pasivo(self):
        d=evaluar(self.p,self.o,self.s);self.assertFalse(d['autoriza_movimiento']);self.assertEqual(d['salida'],'frente')
    def test_sin_odom(self): self.o=self.o[:4];self.checkbad()
    def test_sin_scan(self): self.s=self.s[:4];self.checkbad()
    def test_otros_publicadores(self):
        with self.assertRaises(PrecheckError):evaluar(self.p,self.o,self.s,1)
    def test_fuera_centro(self):self.o[-1]['x']=2.4;self.checkbad()
    def test_rumbo(self):self.o[-1]['yaw']=math.pi/2;self.checkbad()
    def test_movimiento(self):self.o[-1]['v']=.1;self.checkbad()
    def test_giro(self):self.o[-1]['w']=.1;self.checkbad()
    def test_frente_bloqueado(self):self.s[-1]['frontal'][3]=.25;self.checkbad()
    def test_inf_equivale_al_rango(self):self.s[-1]['frontal']=[float('inf')]*25;self.assertEqual(evaluar(self.p,self.o,self.s)['estado'],'precheck_pasivo_correcto')
    def test_nan_descartados(self):self.s[-1]['frontal']=[float('nan')]*25;self.checkbad()
    def test_sin_rayos(self):self.s[-1]['frontal']=[];self.checkbad()
    def test_tiempos_repetidos(self):self.o[-1]['marca']=self.o[-2]['marca'];self.checkbad()
    def test_velocidad_cero(self):self.assertEqual(evaluar(self.p,self.o,self.s)['muestras_odom_validas'],5)
if __name__=='__main__':unittest.main()
