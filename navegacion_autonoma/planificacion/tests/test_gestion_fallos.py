"""Pruebas de la compuerta DFS de fallos, sin dependencias ROS."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gestion_fallos import GestorFallos, CAUSAS_FALLO


class TestGestionFallos(unittest.TestCase):
    def setUp(self):
        self.g = GestorFallos()
        self.g.iniciar('m1', 10, 20)

    def test_arranque(self):
        self.assertEqual(self.g.estado, 'en_curso')

    def test_giro_parcial_no_confirma_llegada(self):
        d = self.g.notificar('m1', 'giro_completado')
        self.assertEqual(d.accion, 'esperar')
        with self.assertRaises(RuntimeError):
            self.g.consumir_llegada('m1')

    def test_tramo_parcial_no_confirma_llegada(self):
        self.assertEqual(self.g.notificar('m1', 'tramo_completado').estado, 'en_curso')

    def test_llegada_autoriza_explicita(self):
        self.assertEqual(self.g.notificar('m1','llegada_confirmada', ahora_s=12).accion, 'autorizar_llegada')
        self.assertEqual(self.g.estado, 'llegada_confirmada')
        self.assertEqual(self.g.consumir_llegada('m1').estado, 'libre')

    def test_fallo_bloquea_y_pide_parada(self):
        for causa in CAUSAS_FALLO:
            with self.subTest(causa=causa):
                g=GestorFallos()
                g.iniciar('x',0,10)
                d=g.notificar('x', causa)
                self.assertEqual((d.estado,d.accion),('bloqueado','solicitar_parada'))

    def test_no_llegada_despues_de_bloqueo(self):
        self.g.notificar('m1','giro_fallido')
        self.assertEqual(self.g.notificar('m1','llegada_confirmada').estado,'bloqueado')
        with self.assertRaises(RuntimeError):
            self.g.consumir_llegada('m1')

    def test_no_iniciar_dos_movimientos(self):
        with self.assertRaises(RuntimeError):
            self.g.iniciar('m2',11,20)

    def test_timeout_exacto_bloquea(self):
        self.assertEqual(self.g.verificar_tiempo('m1',29.9).estado,'en_curso')
        self.assertEqual(self.g.verificar_tiempo('m1',30).razon,'tiempo_agotado')

    def test_llegada_tardia_no_se_acepta(self):
        self.assertEqual(self.g.notificar('m1','llegada_confirmada',ahora_s=31).estado,'bloqueado')

    def test_id_ajeno_rechazado(self):
        with self.assertRaises(ValueError):
            self.g.notificar('m0','llegada_confirmada')

    def test_evento_desconocido_rechazado(self):
        with self.assertRaises(ValueError):
            self.g.notificar('m1','exito')

    def test_argumentos_invalidos(self):
        for invalido in (float('nan'),float('inf'),-1,0):
            with self.subTest(invalido=invalido):
                with self.assertRaises(ValueError):
                    GestorFallos().iniciar('m',0,invalido)
        with self.assertRaises(ValueError):
            self.g.verificar_tiempo('m1', float('nan'))
        with self.assertRaises(ValueError):
            self.g.verificar_tiempo('m1', 9)

    def test_no_reiniciar_sin_dos_confirmaciones(self):
        self.g.notificar('m1','cruce_ambiguo')
        for dfs, parada in ((False,True),(True,False),(False,False)):
            with self.assertRaises(RuntimeError):
                self.g.restablecer_tras_revision('m1',pendiente_dfs_resuelto=dfs,
                                                robot_detenido_confirmado=parada)
        self.assertEqual(self.g.estado,'bloqueado')

    def test_reiniciar_tras_revision_completa(self):
        self.g.notificar('m1','obstaculo_cercano')
        self.g.restablecer_tras_revision('m1',pendiente_dfs_resuelto=True,
                                        robot_detenido_confirmado=True)
        self.assertEqual(self.g.estado,'libre')
        self.assertEqual(self.g.iniciar('m2',20,5).estado,'en_curso')

    def test_no_reutilizar_id_ultimo_movimiento(self):
        self.g.notificar('m1','llegada_confirmada')
        self.g.consumir_llegada('m1')
        with self.assertRaises(ValueError):
            self.g.iniciar('m1',30,10)

    def test_no_restaurar_sin_fallo(self):
        with self.assertRaises(RuntimeError):
            self.g.restablecer_tras_revision('m1',pendiente_dfs_resuelto=True,
                                            robot_detenido_confirmado=True)


if __name__ == '__main__':
    unittest.main()
