import math
import subprocess
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE))

from seguimiento_pasillo_core import SeguimientoPasilloCore


def scan():
    return SimpleNamespace(ranges=[1.0] * 360, angle_min=-math.pi,
                           angle_increment=2 * math.pi / 360,
                           range_min=.05, range_max=8.0)


def odom(x=0.0, y=0.0, yaw=0.0, v=0.0, w=0.0):
    return SimpleNamespace(pose=SimpleNamespace(pose=SimpleNamespace(
        position=SimpleNamespace(x=x, y=y),
        orientation=SimpleNamespace(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2)))),
        twist=SimpleNamespace(twist=SimpleNamespace(
            linear=SimpleNamespace(x=v), angular=SimpleNamespace(z=w))))


class TestSeguimientoPasilloCore(unittest.TestCase):
    def test_componente_no_crea_publicador_y_devuelve_intencion(self):
        core = SeguimientoPasilloCore(mover=True, reloj=lambda: 0.0,
            estimador=lambda _: ((0., 0., 2., .4, .4), None))
        self.assertFalse(hasattr(core, 'create_publisher'))
        self.assertFalse(hasattr(core, 'pub'))
        core.comando(.03, .01)
        self.assertEqual(core.last_cmd, (.03, .01))

    def test_motor_reutiliza_umbral_de_muestras_y_velocidad_original(self):
        core = SeguimientoPasilloCore(mover=True, reloj=lambda: 0.0,
            estimador=lambda _: ((0., 0., 2., .4, .4), None))
        for i in range(1, 6):
            now = i * .05
            core.recibir_odom(odom(), now)
            core.recibir_scan(scan(), now)
            core.paso(now)
        self.assertEqual(core.estado, 'SEGUIR_PASILLO')
        self.assertEqual(core.last_cmd, (.030, 0.0))
        self.assertFalse(core.finalizado)

    def test_cierre_frontal_persistente_sigue_siendo_solo_candidato(self):
        core = SeguimientoPasilloCore(mover=True, validar_cierre_reposo=True,
            reloj=lambda: 0.0,
            estimador=lambda _: ((0., 0., .5, .4, .4), None))
        for i in range(1, 7):
            now = i * .1
            core.recibir_odom(odom(), now)
            core.recibir_scan(scan(), now)
            core.paso(now)
        self.assertEqual(core.estado, 'cierre_frontal_candidato')
        self.assertTrue(core.finalizado)
        self.assertEqual(core.last_cmd, (0., 0.))
        self.assertFalse(hasattr(core, 'id_nodo'))
        self.assertFalse(hasattr(core, 'confirmar_llegada'))

    def test_cli_independiente_conserva_opciones(self):
        script = BASE / 'seguimiento_pasillo_n0_dfs.py'
        r = subprocess.run([sys.executable, '-B', str(script), '--help'],
                           check=False, capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)
        for opcion in ('--mover', '--diagnostico', '--validar-cierre-reposo',
                       '--sesion', '--salida', '--max-segundos', '--max-avance'):
            self.assertIn(opcion, r.stdout)


if __name__ == '__main__':
    unittest.main()
