import importlib.util
import pathlib
import sys
import tempfile
import unittest
from unittest.mock import patch

BASE=pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0,str(BASE))
from preparar_decision_n0_dfs import preparar_decision,EvidenciaInvalida

class FakeP:
    origen='N0'; tipo='explorar'; salida='frente'; id_maniobra='dfs-000002'
class FakeR:
    estado='en_curso'; accion='ejecutar'; propuesta=FakeP()
class FakeNode:
    salidas=('frente','izquierda','atras','derecha'); salida_regreso='atras'
class FakeO:
    _ultima_hora=80.
    class dfs:
        nodos={'N0':FakeNode()}
    def proponer(self,**kw):
        return FakeR()

import json
class TestPrevisualizar(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.p=pathlib.Path(self.tmp.name)
        content={
            'inicio_copia.json':{'sesion_odom':'ses1'},
            'reserva.json':{'id_maniobra':'dfs-000001'},
            'geometria.json':{'eventos':[{'instante_monotonico':30.},{'instante_monotonico':70.}]},
            'reposo.json':{'pose_odom':{'yaw':0.}},
            'conexion_confirmada/conexion_s_n0.json':{'estado':'conexion_confirmada','origen':'S','destino':'N0', 'id_maniobra':'dfs-000001','sesion_odom':'ses1','centro_n0_odom':{'x':2.,'y':0.}}
        }
        for filename,data in content.items():
            f=self.p/filename;f.parent.mkdir(exist_ok=True,parents=True);f.write_text(json.dumps(data))
        self.resumen={'id_maniobra':'dfs-000001','centro_n0_odom':{'x':2.,'y':0.},'nodos_confirmados':2,'recorridos_confirmados':1}
    def test_propuesta_pasiva(self):
        with patch('preparar_decision_n0_dfs.confirmar',return_value=(FakeO(),self.resumen)):
            r=preparar_decision(self.p)
        self.assertFalse(r['autoriza_movimiento'])
        self.assertEqual(r['decision']['salida'],'frente')
        self.assertEqual(r['salidas_exploradas'],['atras'])
    def test_rechaza_id_inconsistente(self):
        f=self.p/'reserva.json'; d=json.loads(f.read_text());d['id_maniobra']='otra';f.write_text(json.dumps(d))
        with self.assertRaises(EvidenciaInvalida): preparar_decision(self.p)
    def test_rechaza_sin_confirmacion(self):
        f=self.p/'conexion_confirmada/conexion_s_n0.json';d=json.loads(f.read_text());d['estado']='pendiente';f.write_text(json.dumps(d))
        with self.assertRaises(EvidenciaInvalida): preparar_decision(self.p)
    def test_rechaza_eventos_invalidos(self):
        f=self.p/'geometria.json';f.write_text(json.dumps({'eventos':[{'instante_monotonico':'mal'}]}))
        with self.assertRaises(EvidenciaInvalida): preparar_decision(self.p)
    def test_rechaza_nodo_inconsistente(self):
        class MalO(FakeO):
            class dfs: nodos={'N0':type('X',(),{'salidas':('atras',),'salida_regreso':'atras'})()}
        with patch('preparar_decision_n0_dfs.confirmar',return_value=(MalO(),self.resumen)):
            with self.assertRaises(EvidenciaInvalida): preparar_decision(self.p)

if __name__=='__main__': unittest.main()
