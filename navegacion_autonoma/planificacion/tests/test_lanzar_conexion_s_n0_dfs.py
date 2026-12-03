"""Pruebas sin ROS: validaciones conservadoras del lanzador paso 12.3."""
import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

SOURCE = Path(__file__).resolve().parents[1] / 'lanzar_conexion_s_n0_dfs.py'
spec = importlib.util.spec_from_file_location('lanzar_conexion_s_n0_dfs', SOURCE)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


class TestLanzador(unittest.TestCase):
    def setUp(self):
        self.inicio = dict(estado='inicio_validado', sesion_odom='laberinto-004',
                           odometria_reciente=True, scan_reciente=True,
                           robot_detenido=True, entrada_habilitada=True)
        self.reserva = dict(estado='pendiente', sesion_odom='laberinto-004',
                            id_maniobra='dfs-000001', instante_reserva_monotonico=1000.,
                            plazo_maniobra_s=360.)
        self.geom = dict(id_maniobra='dfs-000001', estado_captura='geometria_fase4_confirmada',
                         eventos=[{'evento':'iniciada'}])
        self.reposo = dict(id_maniobra='dfs-000001', estado='reposo_validado',
                           evento_controlador_completado=True)

    def test_inicio_valido(self):
        mod.validar_inicio(self.inicio)

    def test_inicio_incompleto(self):
        x=dict(self.inicio, robot_detenido=False)
        with self.assertRaises(mod.LanzamientoRechazado): mod.validar_inicio(x)

    @patch.object(mod.time,'monotonic',return_value=1002.)
    def test_reserva_correcta(self, _mock_reloj):
        self.assertEqual(mod.verificar_reserva(self.reserva,self.inicio,150,8),'dfs-000001')

    @patch.object(mod.time,'monotonic',return_value=1203.)
    def test_reserva_insuficiente(self, _mock_reloj):
        with self.assertRaises(mod.LanzamientoRechazado):
            mod.verificar_reserva(self.reserva,self.inicio,150,8)

    @patch.object(mod.time,'monotonic',return_value=1002.)
    def test_reserva_sesion_ajena(self, _mock_reloj):
        with self.assertRaises(mod.LanzamientoRechazado):
            mod.verificar_reserva(dict(self.reserva,sesion_odom='otra'),self.inicio,150,8)

    @patch.object(mod.time,'monotonic',return_value=1002.)
    def test_id_literal_rechazado(self, _mock_reloj):
        with self.assertRaises(mod.LanzamientoRechazado):
            mod.verificar_reserva(dict(self.reserva,id_maniobra='ID_RESERVADO'),self.inicio,150,8)

    def test_evidencias_validas(self):
        mod.validar_evidencias(self.geom,self.reposo,'dfs-000001')

    def test_evidencia_geometrica_incompleta(self):
        with self.assertRaises(mod.LanzamientoRechazado):
            mod.validar_evidencias(dict(self.geom,estado_captura='incompleto'),self.reposo,'dfs-000001')

    def test_reposo_fallido(self):
        with self.assertRaises(mod.LanzamientoRechazado):
            mod.validar_evidencias(self.geom,dict(self.reposo,estado='fallida'),'dfs-000001')

    def test_id_incorrecto_evidencia(self):
        with self.assertRaises(mod.LanzamientoRechazado):
            mod.validar_evidencias(self.geom,dict(self.reposo,id_maniobra='otro'),'dfs-000001')

    def test_prechequeo_cmd_vel(self):
        self.assertEqual(mod.contar_cmd_vel('Publisher count: 0\nSubscription count: 1\n'),(0,1))

    def test_prechequeo_cmd_vel_invalido(self):
        with self.assertRaises(mod.LanzamientoRechazado): mod.contar_cmd_vel('Unknown topic')

    def test_directorio_no_sobrescribe(self):
        with tempfile.TemporaryDirectory() as tmp:
            a=mod.crear_carpeta(Path(tmp)); b=mod.crear_carpeta(Path(tmp))
            self.assertNotEqual(a,b)

    def test_exige_movimiento_explicito(self):
        with self.assertRaises(SystemExit) as cm:
            mod.main(['--inicio','inexistente.json'])
        self.assertEqual(cm.exception.code,2)


if __name__=='__main__':unittest.main()
