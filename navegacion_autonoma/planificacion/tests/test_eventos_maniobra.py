import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from eventos_maniobra import EventoManiobra, puede_ordenar_velocidad, validar_evento_ros


class TestEventosManiobra(unittest.TestCase):
    def test_serializar(self):
        import json
        obj = EventoManiobra('m-1', 'estado', 'APROXIMAR', 2.5, 'en marcha')
        self.assertEqual(json.loads(obj.serializar())['estado_controlador'], 'APROXIMAR')
    def test_id_vacio(self):
        with self.assertRaises(ValueError): EventoManiobra('', 'estado', 'ESPERA', 1.)
    def test_evento_desconocido(self):
        with self.assertRaises(ValueError): EventoManiobra('m', 'visitado', 'ESPERA', 1.)
    def test_tiempo_invalido(self):
        with self.assertRaises(ValueError): EventoManiobra('m', 'estado', 'ESPERA', float('nan'))
    def test_autoriza_un_publicador(self):
        self.assertTrue(puede_ordenar_velocidad(publicadores=1, suscriptores=1, lecturas_recientes=True, bloqueado=False))
    def test_rechaza_doble_publicacion(self):
        self.assertFalse(puede_ordenar_velocidad(publicadores=2, suscriptores=1, lecturas_recientes=True, bloqueado=False))
    def test_rechaza_sin_puente(self):
        self.assertFalse(puede_ordenar_velocidad(publicadores=1, suscriptores=0, lecturas_recientes=True, bloqueado=False))
    def test_rechaza_lecturas_viejas(self):
        self.assertFalse(puede_ordenar_velocidad(publicadores=1, suscriptores=1, lecturas_recientes=False, bloqueado=False))
    def test_rechaza_bloqueo(self):
        self.assertFalse(puede_ordenar_velocidad(publicadores=1, suscriptores=1, lecturas_recientes=True, bloqueado=True))
    def test_rechaza_bool_como_conteo(self):
        self.assertFalse(puede_ordenar_velocidad(publicadores=True, suscriptores=1, lecturas_recientes=True, bloqueado=False))
    def test_evento_session_id_compatible_y_requerido_al_validar(self):
        obj = EventoManiobra('m-1', 'estado', 'SEGUIR_PASILLO', 2.5,
                             session_id='s-1')
        import json
        wire = json.loads(obj.serializar())
        self.assertEqual(wire['session_id'], 's-1')
        evento = validar_evento_ros(obj.serializar(), session_id='s-1',
                                    id_maniobra='m-1', ultimo_instante_s=2.0,
                                    ahora_s=2.6)
        self.assertEqual(evento.session_id, 's-1')
    def test_rechaza_eventos_tardios_duplicados_o_de_otra_sesion(self):
        import json
        casos = (
            ('s-2', 2.5, 2.6, 'otra sesión'),
            ('s-1', 1.0, 2.6, 'tardío'),
            ('s-1', 2.0, 2.6, 'duplicado'),
        )
        for session, instante, ahora, _ in casos:
            texto = json.dumps({'id_maniobra':'m-1','evento':'estado',
                'estado_controlador':'SEGUIR_PASILLO','instante_monotonico':instante,
                'session_id':session})
            with self.subTest(session=session, instante=instante), self.assertRaises(ValueError):
                validar_evento_ros(texto, session_id='s-1', id_maniobra='m-1',
                                   ultimo_instante_s=2.0, ahora_s=ahora)

if __name__ == '__main__':unittest.main()
