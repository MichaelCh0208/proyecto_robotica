import unittest
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from enlace_inicio_cruce_dfs import preparar, confirmar


def inicio():
    return {'sesion_odom':'sesion_test','estado':'inicio_validado',
            'odometria_reciente':True,'scan_reciente':True,
            'robot_detenido':True,'entrada_habilitada':True,
            'pose_odom':{'x':0.,'y':0.,'yaw':0.,'velocidad_lineal':0.,'velocidad_angular':0.},
            'geometria_local':{'ancho_estimado_m':.8,'frente_sin_obstaculo_proximo':True}}


def datos():
    a=inicio()
    r=preparar(a,instante_reserva_s=10.,plazo_maniobra_s=150.)
    mid=r['id_maniobra']
    ev=[(11.,'iniciada','ESPERA','inicio'),(12.,'estado','BUSCAR_CRUCE','ancho'),
        (40.,'estado','APROXIMAR','Centro=2.113 odom; faltante=1.036 m; bordes=(1.717,1.711); M=0.798'),
        (90.,'estado','PARADA_CENTRO','faltante'),(91.,'completada','PARADA_CENTRO','terminó')]
    g={'id_maniobra':mid,'estado_captura':'geometria_fase4_confirmada',
       'eventos':[dict(id_maniobra=mid,instante_monotonico=t,evento=e,
                      estado_controlador=st,detalle=de) for t,e,st,de in ev]}
    p={'id_maniobra':mid,'estado':'reposo_validado',
       'evento_controlador_completado':True,'muestras_reposo':5,
       'centro_geometrico_validado':False,'nodo_dfs_registrado':False,
       'pose_odom':dict(x=2.088,y=0.001,yaw=0.001,velocidad_lineal=0.,velocidad_angular=0.)}
    return a,r,g,p


class TestEnlaceInicioCruceDFS(unittest.TestCase):
    def test_reserva_previa_no_crea_arista(self):
        a,r,_,_=datos()
        self.assertEqual(r['origen'],'S')
        self.assertEqual(r['salida'],'frente')
        self.assertEqual(r['estado'],'pendiente')
    def test_conexion_confirmada(self):
        a,r,g,p=datos()
        o,res=confirmar(a,r,g,p,instante_confirmacion_s=92.)
        self.assertEqual(res['estado'],'conexion_confirmada')
        self.assertEqual(o.dfs.pila,['S','N0'])
        self.assertEqual(o.registro.grafo_confirmado()[1],[('S','N0',r['id_maniobra'])])
    def test_sesion_diferente(self):
        a,r,g,p=datos();a['sesion_odom']='otra'
        with self.assertRaises(ValueError): confirmar(a,r,g,p,instante_confirmacion_s=92.)
    def test_evidencia_de_otra_maniobra(self):
        a,r,g,p=datos();p['id_maniobra']='otra'
        with self.assertRaises(ValueError): confirmar(a,r,g,p,instante_confirmacion_s=92.)
    def test_inicio_alterado(self):
        a,r,g,p=datos();a['pose_odom']['x']=.3
        with self.assertRaises(ValueError): confirmar(a,r,g,p,instante_confirmacion_s=92.)
    def test_evento_antes_de_reserva(self):
        a,r,g,p=datos();g['eventos'][0]['instante_monotonico']=9.
        with self.assertRaises(ValueError): confirmar(a,r,g,p,instante_confirmacion_s=92.)
    def test_maniobra_vencida(self):
        a,r,g,p=datos();r['plazo_maniobra_s']=50.
        with self.assertRaises(ValueError): confirmar(a,r,g,p,instante_confirmacion_s=92.)
    def test_reposo_no_validado(self):
        a,r,g,p=datos();p['estado']='incompleto'
        with self.assertRaises(ValueError): confirmar(a,r,g,p,instante_confirmacion_s=92.)
    def test_centro_fuera_del_pasillo(self):
        a,r,g,p=datos();a['pose_odom']['yaw']=1.
        # Modificar referencia conserva hash necesario para aislar la comprobación.
        from enlace_inicio_cruce_dfs import _hash_documento
        r['huella_inicio_sha256']=_hash_documento(a)
        with self.assertRaises(ValueError): confirmar(a,r,g,p,instante_confirmacion_s=92.)
    def test_no_acepta_doble_confirmacion(self):
        a,r,g,p=datos();r['estado']='confirmado'
        with self.assertRaises(ValueError): confirmar(a,r,g,p,instante_confirmacion_s=92.)
    def test_rechaza_sin_evidencia_geom(self):
        a,r,g,p=datos();g['estado_captura']='incompleto'
        with self.assertRaises(ValueError): confirmar(a,r,g,p,instante_confirmacion_s=92.)
    def test_rechaza_duracion_invalida(self):
        with self.assertRaises(ValueError): preparar(inicio(),instante_reserva_s=3.,plazo_maniobra_s=-1.)

if __name__=='__main__':unittest.main()
