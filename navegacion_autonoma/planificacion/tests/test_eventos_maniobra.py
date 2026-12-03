import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from eventos_maniobra import EventoManiobra, puede_ordenar_velocidad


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

if __name__ == '__main__':unittest.main()
