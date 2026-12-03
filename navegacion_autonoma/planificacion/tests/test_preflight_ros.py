import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from preflight_ros import TIPO_CMD, diagnosticar, scan_valido, odom_valida


class TestPreflightROS(unittest.TestCase):
    def base(self, **cambios):
        datos = dict(tiempo_actual=10., ultimo_scan=9.8,
                     ultimo_odom=9.8, scan_correcto=True,
                     odom_correcta=True, tipos_publicadores_cmd=[])
        datos.update(cambios)
        return diagnosticar(**datos)

    def test_sensores_recientes_y_sin_publicadores(self):
        self.assertTrue(self.base().apto_preflight)

    def test_sin_scan(self):
        self.assertFalse(self.base(ultimo_scan=None).apto_preflight)

    def test_scan_antiguo(self):
        self.assertFalse(self.base(ultimo_scan=8.).apto_preflight)

    def test_odom_antigua(self):
        self.assertFalse(self.base(ultimo_odom=8.).apto_preflight)

    def test_scan_invalidado(self):
        self.assertFalse(self.base(scan_correcto=False).apto_preflight)

    def test_un_publicador_compatible_es_advertencia(self):
        x=self.base(tipos_publicadores_cmd=[TIPO_CMD])
        self.assertTrue(x.apto_preflight)
        self.assertTrue(x.observaciones)

    def test_dos_publicadores_bloquean(self):
        self.assertFalse(self.base(tipos_publicadores_cmd=[TIPO_CMD,TIPO_CMD]).apto_preflight)

    def test_tipo_cmd_no_compatible(self):
        self.assertFalse(self.base(tipos_publicadores_cmd=['geometry_msgs/msg/Twist']).apto_preflight)

    def test_scan_infinito_es_posible(self):
        self.assertTrue(scan_valido([1.0,float('inf')],0.1,3.5,0.01))

    def test_scan_nan_invalido(self):
        self.assertFalse(scan_valido([1.0,float('nan')],0.1,3.5,0.01))

    def test_odom_correcta(self):
        self.assertTrue(odom_valida(0,0,[0,0,0,1],0,0))

    def test_odom_cuaternion_nulo(self):
        self.assertFalse(odom_valida(0,0,[0,0,0,0],0,0))

    def test_reloj_futuro(self):
        self.assertFalse(self.base(ultimo_scan=11.).apto_preflight)

    def test_tolerancia_exacta(self):
        self.assertTrue(self.base(ultimo_scan=9.2).apto_preflight)


if __name__=='__main__':
    unittest.main()
