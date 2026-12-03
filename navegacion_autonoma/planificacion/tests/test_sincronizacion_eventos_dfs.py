import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sincronizacion_eventos_dfs import receptores_listos, validar_reserva_antes_de_mover

def ep(n, ns='/'):
    return SimpleNamespace(node_name=n, node_namespace=ns)

class TestSincronizacionEventos(unittest.TestCase):
    def test_ambos_receptores(self):
        self.assertTrue(receptores_listos([ep('monitor_geometria_raiz_dfs'), ep('monitor_llegada_ros_dfs')]))
    def test_sin_receptores(self):
        self.assertFalse(receptores_listos([]))
    def test_solo_uno(self):
        self.assertFalse(receptores_listos([ep('monitor_llegada_ros_dfs')]))
    def test_dos_repetidos_no_bastan(self):
        self.assertFalse(receptores_listos([ep('monitor_llegada_ros_dfs'), ep('monitor_llegada_ros_dfs')]))
    def test_no_reemplazar_con_otros_nodos(self):
        self.assertFalse(receptores_listos([ep('monitor_geometria_raiz_dfs'), ep('ros2cli')]))
    def test_namespace_incorrecto(self):
        self.assertFalse(receptores_listos([ep('monitor_geometria_raiz_dfs'), ep('monitor_llegada_ros_dfs', '/otro')]))
    def test_otros_suscriptores_adicionales(self):
        self.assertTrue(receptores_listos([ep('observador'), ep('monitor_geometria_raiz_dfs'), ep('monitor_llegada_ros_dfs')]))
    def test_endpoint_incompleto(self):
        self.assertFalse(receptores_listos([SimpleNamespace(node_name='monitor_llegada_ros_dfs'), ep('monitor_geometria_raiz_dfs')]))

class TestReservaDFS(unittest.TestCase):
    def setUp(self):
        self.r = dict(tipo='reserva_s_n0', estado='pendiente',
                      id_maniobra='dfs-000001', origen='S', destino='N0',
                      instante_reserva_monotonico=100.0, plazo_maniobra_s=240.0)
    def test_vigente_con_plazo(self):
        self.assertEqual(validar_reserva_antes_de_mover(self.r,'dfs-000001',110,150),230)
    def test_vencida(self):
        with self.assertRaises(ValueError):
            validar_reserva_antes_de_mover(self.r,'dfs-000001',341,150)
    def test_plazo_insuficiente(self):
        with self.assertRaises(ValueError):
            validar_reserva_antes_de_mover(self.r,'dfs-000001',250,150)
    def test_id_incorrecto(self):
        with self.assertRaises(ValueError):
            validar_reserva_antes_de_mover(self.r,'dfs-000002',110,150)
    def test_no_pendiente(self):
        self.r['estado']='confirmada'
        with self.assertRaises(ValueError):
            validar_reserva_antes_de_mover(self.r,'dfs-000001',110,150)
    def test_origen_incorrecto(self):
        self.r['origen']='N1'
        with self.assertRaises(ValueError):
            validar_reserva_antes_de_mover(self.r,'dfs-000001',110,150)

if __name__ == '__main__':
    unittest.main()
