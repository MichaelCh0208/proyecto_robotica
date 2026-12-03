import json
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from validacion_llegada_ros import ValidadorLlegada, PoseReposo


def ev(tipo, estado, t, id='prueba-centro-005'):
    return json.dumps(dict(id_maniobra=id, evento=tipo, estado_controlador=estado,
                           instante_monotonico=t, detalle=''))


class TestValidacionLlegada(unittest.TestCase):
    def setUp(self):
        self.v = ValidadorLlegada('prueba-centro-005')

    def secuencia(self):
        for k, (tipo, estado) in enumerate([
            ('iniciada','ESPERA'),('estado','BUSCAR_CRUCE'),
            ('estado','APROXIMAR'),('estado','PARADA_CENTRO'),
            ('completada','PARADA_CENTRO')]):
            self.v.registrar_evento(ev(tipo,estado,10+k),10+k)

    def test_sin_inicio_no_confirma(self):
        with self.assertRaises(ValueError):
            self.v.registrar_evento(ev('estado','BUSCAR_CRUCE',1),1)

    def test_no_acepta_final_sin_parada(self):
        self.v.registrar_evento(ev('iniciada','ESPERA',1),1)
        with self.assertRaises(ValueError):
            self.v.registrar_evento(ev('completada','PARADA_CENTRO',2),2)

    def test_filtra_otra_maniobra(self):
        self.assertFalse(self.v.registrar_evento(ev('iniciada','ESPERA',1,'otra'),1))
        self.assertFalse(self.v.iniciada)

    def test_reposo_posterior_valido(self):
        self.secuencia()
        for j in range(5):
            t=14.1+j*0.15
            self.v.registrar_scan(t)
            self.v.registrar_odom(PoseReposo(2.1,0.0,0.0,0.001,0.002,t))
        r=self.v.resultado(14.75)
        self.assertEqual(r['estado'],'reposo_validado')
        self.assertFalse(r['nodo_dfs_registrado'])
        self.assertFalse(r['centro_geometrico_validado'])

    def test_odom_frecuente_cumple_ventana_sin_depender_ultimas_cinco(self):
        self.secuencia()
        # 20 Hz: las últimas cinco muestras solo cubren 0.20 s, no 0.40 s.
        for j in range(13):
            t = 14.1 + j * .05
            self.v.registrar_scan(t)
            self.v.registrar_odom(PoseReposo(2.1, 0, 0, 0, 0, t))
        self.assertEqual(len(self.v.reposos), 5)
        self.assertEqual(self.v.resultado(14.71)['estado'], 'reposo_validado')

    def test_movimiento_reinicia_duracion_aun_con_muestras_previas(self):
        self.secuencia()
        for j in range(10):
            t = 14.1 + j * .05
            self.v.registrar_scan(t)
            self.v.registrar_odom(PoseReposo(2.1, 0, 0, 0, 0, t))
        self.v.registrar_odom(PoseReposo(2.1, 0, 0, .1, 0, 14.6))
        self.assertIsNone(self.v.inicio_reposo_s)
        for j in range(5):
            t = 14.65 + j * .05
            self.v.registrar_scan(t)
            self.v.registrar_odom(PoseReposo(2.1, 0, 0, 0, 0, t))
        self.assertEqual(self.v.resultado(14.86)['estado'], 'verificando_reposo')

    def test_no_basta_evento_completado(self):
        self.secuencia()
        self.assertNotEqual(self.v.resultado(14.1)['estado'],'reposo_validado')

    def test_movimiento_reinicia_ventana(self):
        self.secuencia()
        self.v.registrar_scan(15)
        for j in range(4):
            self.v.registrar_odom(PoseReposo(2.1,0,0,.001,0,14.1+j*.1))
        self.v.registrar_odom(PoseReposo(2.1,0,0,.1,0,14.6))
        self.assertEqual(len(self.v.reposos),0)

    def test_odom_anterior_a_evento_no_cuenta(self):
        self.secuencia()
        self.v.registrar_odom(PoseReposo(2.1,0,0,0,0,13.9))
        self.assertEqual(len(self.v.reposos),0)

    def test_scan_antiguo_no_valida(self):
        self.secuencia()
        self.v.registrar_scan(14.0)
        for j in range(5):
            t=14.1+j*.15
            self.v.registrar_odom(PoseReposo(2,0,0,0,0,t))
        self.assertEqual(self.v.resultado(16)['estado'],'sensores_desactualizados')

    def test_fallo_no_confirma(self):
        self.v.registrar_evento(ev('iniciada','ESPERA',1),1)
        self.v.registrar_evento(ev('fallida','ESPERA',2),2)
        self.assertEqual(self.v.resultado(3)['estado'],'fallida')

    def test_evento_tardio_rechazado(self):
        self.v.registrar_evento(ev('iniciada','ESPERA',1),1)
        self.v.registrar_evento(ev('estado','BUSCAR_CRUCE',2),2)
        self.v.registrar_evento(ev('estado','APROXIMAR',3),3)
        self.v.registrar_evento(ev('estado','PARADA_CENTRO',4),4)
        with self.assertRaises(ValueError):
            self.v.registrar_evento(ev('completada','PARADA_CENTRO',5),9)

    def test_reloj_retrocede_rechazado(self):
        self.v.registrar_evento(ev('iniciada','ESPERA',2),2)
        with self.assertRaises(ValueError):
            self.v.registrar_evento(ev('estado','BUSCAR_CRUCE',1),1)


if __name__=='__main__':
    unittest.main()
