import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from evidencia_raiz_dfs import validar_eventos, construir_raiz

ID = 'prueba-centro-007'
DETALLE = 'Centro=2.113 odom; faltante=1.036 m; bordes=(1.717,1.711); M=0.798'


def eventos():
    return [
        dict(id_maniobra=ID, evento='iniciada', estado_controlador='ESPERA', instante_monotonico=1, detalle='Inicio'),
        dict(id_maniobra=ID, evento='estado', estado_controlador='BUSCAR_CRUCE', instante_monotonico=2, detalle='Ancho'),
        dict(id_maniobra=ID, evento='estado', estado_controlador='APROXIMAR', instante_monotonico=3, detalle=DETALLE),
        dict(id_maniobra=ID, evento='estado', estado_controlador='PARADA_CENTRO', instante_monotonico=4, detalle='Faltante'),
        dict(id_maniobra=ID, evento='completada', estado_controlador='PARADA_CENTRO', instante_monotonico=5, detalle='Terminó'),
    ]


def reposo():
    return dict(id_maniobra=ID, estado='reposo_validado', evento_controlador_completado=True,
                muestras_reposo=5, centro_geometrico_validado=False, nodo_dfs_registrado=False,
                pose_odom=dict(x=2.088, y=0.001, yaw=0.001, velocidad_lineal=0., velocidad_angular=0.))


def captura():
    return dict(id_maniobra=ID, estado_captura='geometria_fase4_confirmada', eventos=eventos())


class TestEvidenciaRaiz(unittest.TestCase):
    def test_registro_con_doble_evidencia(self):
        o, r = construir_raiz(reposo(), captura())
        self.assertEqual(tuple(o.dfs.nodos), ('N0',))
        self.assertEqual(o.registro.grafo_confirmado()[1], [])
        self.assertEqual(o.dfs.nodos['N0'].usadas, set())
        self.assertEqual(len(r['salidas_confirmadas_relativas']), 4)
    def test_sin_reposo(self):
        d=reposo(); d['estado']='incompleto'
        with self.assertRaises(ValueError): construir_raiz(d,captura())
    def test_id_diferente(self):
        d=reposo(); d['id_maniobra']='otra'
        with self.assertRaises(ValueError): construir_raiz(d,captura())
    def test_maniobra_fallida(self):
        e=eventos(); e[-1]['evento']='fallida'
        with self.assertRaises(ValueError): validar_eventos(e,ID)
    def test_sin_aproximar(self):
        e=eventos(); del e[2]
        with self.assertRaises(ValueError): validar_eventos(e,ID)
    def test_bordes_incompatibles(self):
        e=eventos(); e[2]['detalle']=DETALLE.replace('1.711','1.000')
        with self.assertRaises(ValueError): validar_eventos(e,ID)
    def test_centros_incompatibles(self):
        e=eventos(); e[2]['detalle']=DETALLE.replace('2.113','2.600')
        with self.assertRaises(ValueError): validar_eventos(e,ID)
    def test_salida_sin_completada(self):
        with self.assertRaises(ValueError): validar_eventos(eventos()[:-1],ID)
    def test_centro_demasiado_lejos(self):
        d=reposo(); d['pose_odom']['x']=1.85
        with self.assertRaises(ValueError): construir_raiz(d,captura())
    def test_velocidad_no_nula(self):
        d=reposo(); d['pose_odom']['velocidad_lineal']=0.04
        with self.assertRaises(ValueError): construir_raiz(d,captura())
    def test_muestra_reposo_insuficiente(self):
        d=reposo(); d['muestras_reposo']=4
        with self.assertRaises(ValueError): construir_raiz(d,captura())
    def test_eventos_en_desorden(self):
        e=eventos(); e[2]['instante_monotonico']=0
        with self.assertRaises(ValueError): validar_eventos(e,ID)
    def test_retorno_no_crea_arista(self):
        o,_ = construir_raiz(reposo(),captura())
        self.assertEqual(o.registro.grafo_confirmado()[0]['N0'][0], o.reconocedor.nodos[0].centro.x)

if __name__ == '__main__': unittest.main()
