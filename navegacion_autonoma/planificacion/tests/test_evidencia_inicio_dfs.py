import sys
import unittest
import math
import tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from evidencia_inicio_dfs import ValidadorInicio,MuestraOdom
from registrar_inicio_real_dfs import registrar_inicio_desde_evidencia

class TestInicio(unittest.TestCase):
    def setUp(self):
        self.v=ValidadorInicio(sesion_odom='sesion-001')

    def scan(self,t,iz=.4,dr=.4,fr=float('inf')):
        rays=[float('inf')]*360
        for i in range(360):
            if abs(i-90)<=7: rays[i]=iz
            if abs(i-270)<=7: rays[i]=dr
            if i<=7 or i>=353: rays[i]=fr
        self.v.registrar_scan(tiempo=t,ranges=rays,angle_min=0,angle_increment=math.tau/360,
                              range_min=.12,range_max=3.5)

    def odom(self,t,v=0.,w=0.):
        self.v.registrar_odom(MuestraOdom(t,0.,0.,0.,v,w))

    def preparar(self):
        for i in range(6):
            self.scan(.1*i)
            self.odom(.1*i)
        return self.v.resultado(.55)

    def test_inicio_correcto(self):
        self.assertEqual(self.preparar()['estado'],'inicio_validado')

    def test_cinco_barridos_obligatorios(self):
        for i in range(6):self.odom(.1*i)
        self.scan(.5)
        self.assertEqual(self.v.resultado(.55)['estado'],'pendiente')

    def test_menos_cinco_odometria(self):
        for i in range(6):self.scan(.1*i)
        for i in range(4):self.odom(.1*i)
        self.assertEqual(self.v.resultado(.55)['estado'],'pendiente')

    def test_movimiento_reinicia_reposo(self):
        self.preparar()
        self.odom(.6,v=.1)
        self.assertEqual(self.v.resultado(.61)['estado'],'pendiente')

    def test_frente_obstruido(self):
        for i in range(6):
            self.scan(.1*i,fr=.3); self.odom(.1*i)
        self.assertEqual(self.v.resultado(.55)['estado'],'pendiente')

    def test_pasillo_demasiado_ancho(self):
        for i in range(6):
            self.scan(.1*i,iz=.9,dr=.9); self.odom(.1*i)
        self.assertEqual(self.v.resultado(.55)['estado'],'pendiente')

    def test_descentrado(self):
        for i in range(6):
            self.scan(.1*i,iz=.2,dr=.6); self.odom(.1*i)
        self.assertEqual(self.v.resultado(.55)['estado'],'pendiente')

    def test_lecturas_viejas(self):
        self.preparar()
        self.assertEqual(self.v.resultado(2.0)['estado'],'pendiente')

    def test_reloj_odom_retrocede(self):
        self.odom(1.)
        with self.assertRaises(ValueError):self.odom(.1)

    def test_sesion_vacia(self):
        with self.assertRaises(ValueError):ValidadorInicio(sesion_odom='')

    def test_registrar_real_inicio(self):
        datos=self.preparar()
        with tempfile.TemporaryDirectory() as tmp:
            res=registrar_inicio_desde_evidencia(datos,salida=tmp)
            self.assertEqual(res['id_nodo'],'S')
            self.assertTrue((Path(tmp)/'grafo.svg').exists())
            self.assertEqual(res['grafo_conexiones_confirmadas'],0)

    def test_rechazar_evidencia_incompleta(self):
        datos=self.preparar(); datos['estado']='incompleto'
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError):registrar_inicio_desde_evidencia(datos,salida=tmp)

    def test_rechazar_falso_reposo(self):
        datos=self.preparar(); datos['robot_detenido']=False
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError):registrar_inicio_desde_evidencia(datos,salida=tmp)

if __name__=='__main__':unittest.main()
