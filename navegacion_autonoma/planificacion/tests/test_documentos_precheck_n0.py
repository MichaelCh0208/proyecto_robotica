import json,sys,tempfile,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from precheck_salida_n0_dfs import validar_documentos,PrecheckError

class Documentos(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        self.p=Path(self.tmp.name);(self.p/'conexion_confirmada').mkdir()
        self.docs={
            'conexion_confirmada/conexion_s_n0.json':{'estado':'conexion_confirmada','origen':'S','destino':'N0','id_maniobra':'dfs-000001','sesion_odom':'s','centro_n0_odom':{'x':2.1,'y':0}},
            'reserva.json':{'id_maniobra':'dfs-000001','sesion_odom':'s'},
            'reposo.json':{'pose_odom':{'x':2.08,'y':0,'yaw':0.01}},
            'inicio_copia.json':{'sesion_odom':'s'},
            'decision.json':{'tipo':'previsualizacion_decision_n0','sesion_odom':'s','conexion_previa':'dfs-000001','origen':'N0','salida_regreso':'atras','salidas_exploradas':['atras'],'autoriza_movimiento':False,'decision':{'tipo':'explorar','salida':'frente','giro_relativo_grados':0.0,'rumbo_odom_llegada_rad':0.01}}}
        self.grabar()
    def grabar(self):
        for n,v in self.docs.items(): (self.p/n).write_text(json.dumps(v))
    def test_identidad_valida(self):self.assertEqual(validar_documentos(self.p,self.p/'decision.json')['sesion_odom'],'s')
    def test_sesion_diferente(self):
        self.docs['decision.json']['sesion_odom']='otra';self.grabar()
        with self.assertRaises(PrecheckError):validar_documentos(self.p,self.p/'decision.json')
    def test_arista_inexistente(self):
        self.docs['conexion_confirmada/conexion_s_n0.json']['estado']='pendiente';self.grabar()
        with self.assertRaises(PrecheckError):validar_documentos(self.p,self.p/'decision.json')
    def test_salida_no_frontal(self):
        self.docs['decision.json']['decision']['salida']='derecha';self.grabar()
        with self.assertRaises(PrecheckError):validar_documentos(self.p,self.p/'decision.json')
    def test_fuera_de_centro_historico(self):
        self.docs['reposo.json']['pose_odom']['x']=0.;self.grabar()
        with self.assertRaises(PrecheckError):validar_documentos(self.p,self.p/'decision.json')
    def test_no_permitir_autorizacion(self):
        self.docs['decision.json']['autoriza_movimiento']=True;self.grabar()
        with self.assertRaises(PrecheckError):validar_documentos(self.p,self.p/'decision.json')
if __name__=='__main__':unittest.main()
