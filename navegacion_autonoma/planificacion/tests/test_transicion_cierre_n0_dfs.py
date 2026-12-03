"""Regresión de PARADA_CIERRE contra el motor real, sin crear ROS."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE))
import seguimiento_pasillo_n0_dfs as controlador
from seguimiento_pasillo_core import SeguimientoPasilloCore


class Reloj:
    def __init__(self):
        self.ahora = 10.0

    def monotonic(self):
        return self.ahora


RELOJ = Reloj()


class TestTransicionCierre(unittest.TestCase):
    def setUp(self):
        RELOJ.ahora = 10.0
        self.nodo = SeguimientoPasilloCore(
            mover=False, max_segundos=20.0, max_avance=.20,
            reloj=RELOJ.monotonic,
            estimador=lambda scan: (scan.lectura, None))
        n = self.nodo
        n.estado = 'PARADA_CIERRE'
        n.finalizado = False
        n.motivo = ''
        n.start = 9.0
        n.tscan = RELOJ.ahora
        n.todom = RELOJ.ahora
        n.seq_scan = 0
        n.seq_odom = 0
        n.procesado = 0
        n.ultima_odom_reposo = 0
        n.racha_cierre = 0
        n.reposo = 0
        n.p0 = (0.0, 0.0, 0.0)
        n.odom = SimpleNamespace(twist=SimpleNamespace(twist=SimpleNamespace(
            linear=SimpleNamespace(x=0.0), angular=SimpleNamespace(z=0.0))))
        n.scan = SimpleNamespace(lectura=(.003, .01, .575, .40, .40))
        n.pose = lambda: (0.0, 0.0, 0.0)
        n.odometria_segura = lambda pose: None
        n._hay_publicador_externo = lambda: False
        n.comandos = []
        n.comando = lambda v=0.0, w=0.0: n.comandos.append((v, w))

    def barrido(self, frente=0.575, lectura_valida=True, v=0.0, w=0.0):
        n = self.nodo
        RELOJ.ahora += .15
        n.tscan = RELOJ.ahora
        n.todom = RELOJ.ahora
        n.seq_scan += 1
        n.seq_odom += 1
        n.scan = SimpleNamespace(lectura=(
            (.003, .01, frente, .40, .40) if lectura_valida else None
        ))
        n.odom.twist.twist.linear.x = v
        n.odom.twist.twist.angular.z = w
        n.paso()

    def test_cinco_barridos_y_reposos_completan_cierre(self):
        for _ in range(4):
            self.barrido()
            self.assertFalse(self.nodo.finalizado)
        self.barrido()
        self.assertTrue(self.nodo.finalizado)
        self.assertEqual(self.nodo.estado, 'cierre_frontal_candidato')
        self.assertEqual(self.nodo.racha_cierre, 5)
        self.assertEqual(self.nodo.reposo, 5)
        self.assertTrue(all(v == 0.0 and w == 0.0 for v, w in self.nodo.comandos))

    def test_superar_umbral_permanencia_reinicia_racha(self):
        for _ in range(3):
            self.barrido()
        self.barrido(frente=0.581)
        self.assertEqual(self.nodo.racha_cierre, 0)
        self.assertFalse(self.nodo.finalizado)

    def test_lectura_invalida_reinicia_racha(self):
        for _ in range(3):
            self.barrido()
        self.barrido(lectura_valida=False)
        self.assertEqual(self.nodo.racha_cierre, 0)
        self.assertFalse(self.nodo.finalizado)

    def test_limite_tiempo_conserva_evidencia(self):
        for _ in range(3):
            self.barrido()
        RELOJ.ahora = 30.0
        self.nodo.tscan = RELOJ.ahora
        self.nodo.todom = RELOJ.ahora
        self.nodo.paso()
        self.assertEqual(self.nodo.estado, 'limite_tiempo')
        self.assertEqual(self.nodo.racha_cierre, 3)
        self.assertEqual(self.nodo.reposo, 3)
        self.assertTrue(self.nodo.finalizado)
        self.assertTrue(all(v == 0.0 and w == 0.0 for v, w in self.nodo.comandos))


if __name__ == '__main__':
    unittest.main()
