"""Pruebas aisladas del método original paso()/detener() del controlador.

No inicia ROS, no crea publicadores y no mueve el robot.
"""
import ast
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE))
import seguimiento_pasillo_n0_dfs as controlador


class Reloj:
    ahora = 100.0
    def monotonic(self):
        return self.ahora

RELOJ = Reloj()
ARGS = SimpleNamespace(max_segundos=20.0, max_avance=0.20, mover=False,
                       validar_cierre_reposo=True)


def clase_aislada():
    fuente = (BASE / 'seguimiento_pasillo_n0_dfs.py').read_text(encoding='utf-8')
    arbol = ast.parse(fuente)
    clase = next(x for x in ast.walk(arbol)
                 if isinstance(x, ast.ClassDef) and x.name == 'Seguimiento')
    metodos = [x for x in clase.body
               if isinstance(x, ast.FunctionDef) and x.name in ('paso', 'detener')]
    assert len(metodos) == 2
    aislada = ast.ClassDef(name='NodoAislado', bases=[], keywords=[],
                           body=metodos, decorator_list=[])
    modulo = ast.fix_missing_locations(ast.Module(body=[aislada], type_ignores=[]))
    entorno = dict(time=RELOJ, args=ARGS, math=math,
                   MAX_EDAD=controlador.MAX_EDAD,
                   MUESTRAS=controlador.MUESTRAS,
                   UMBRAL_PARADA=controlador.UMBRAL_PARADA,
                   UMBRAL_PERMANENCIA=controlador.UMBRAL_PERMANENCIA,
                   UMBRAL_REPOSO_V=controlador.UMBRAL_REPOSO_V,
                   UMBRAL_REPOSO_W=controlador.UMBRAL_REPOSO_W,
                   evaluar_medicion=controlador.evaluar_medicion,
                   estimar_errores=lambda s: (s.lectura, None))
    exec(compile(modulo, str(BASE / 'seguimiento_pasillo_n0_dfs.py'), 'exec'), entorno)
    return entorno['NodoAislado']


class TestValidacionCierreEnReposo(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.Nodo = clase_aislada()

    def setUp(self):
        RELOJ.ahora = 100.0
        n = self.Nodo()
        n.pub = None
        n.validacion_cierre_iniciada = False
        n.estado = 'ESPERA_SENSORES'
        n.finalizado = False
        n.motivo = ''
        n.start = 99.0
        n.seq_scan = 1
        n.seq_odom = 1
        n.procesado = -1
        n.ultima_odom_reposo = -1
        n.racha_cierre = 0
        n.reposo = 0
        n.p0 = None
        n.tscan = 100.0
        n.todom = 100.0
        n.info = None
        n.scan = SimpleNamespace(lectura=(.002, .005, .57, .40, .40))
        v = SimpleNamespace(x=0.0)
        w = SimpleNamespace(z=0.0)
        n.odom = SimpleNamespace(twist=SimpleNamespace(twist=SimpleNamespace(linear=v, angular=w)))
        n.pose = lambda: (5.18, 0.0, 0.0)
        n.odometria_segura = lambda pose: None
        n.publicar_externo = lambda: False
        n.seguridad_bruta = lambda scan: (True, None)
        n.comandos = []
        n.comando = lambda v=0., w=0.: n.comandos.append((v, w))
        n.get_logger = lambda: SimpleNamespace(info=lambda *_: None)
        self.n = n

    def nueva_muestra(self, *, frente=.57, v=0., w=0.):
        RELOJ.ahora += .05
        self.n.tscan = RELOJ.ahora
        self.n.todom = RELOJ.ahora
        self.n.seq_scan += 1
        self.n.seq_odom += 1
        self.n.scan.lectura = (.002, .005, frente, .40, .40)
        self.n.odom.twist.twist.linear.x = v
        self.n.odom.twist.twist.angular.z = w
        self.n.paso()

    def test_entrada_no_cuenta_muestras_previas(self):
        self.n.paso()
        self.assertEqual(self.n.estado, 'PARADA_CIERRE')
        self.assertTrue(self.n.validacion_cierre_iniciada)
        self.assertEqual(self.n.p0, (5.18, 0., 0.))
        self.assertEqual(self.n.procesado, 1)
        self.assertEqual((self.n.racha_cierre, self.n.reposo), (0, 0))
        self.assertEqual(self.n.comandos, [(0., 0.)])
        self.n.paso()  # no llegan nuevos mensajes
        self.assertEqual((self.n.racha_cierre, self.n.reposo), (0, 0))

    def test_cinco_muestras_llegan_a_candidato(self):
        self.n.paso()
        for _ in range(5):
            self.nueva_muestra()
        self.assertEqual(self.n.estado, 'cierre_frontal_candidato')
        self.assertTrue(self.n.finalizado)
        self.assertEqual((self.n.racha_cierre, self.n.reposo), (5, 5))
        self.assertTrue(all(v == 0 and w == 0 for v, w in self.n.comandos))

    def test_movil_al_iniciar_aborta(self):
        self.n.odom.twist.twist.linear.x = .01
        self.n.paso()
        self.assertTrue(self.n.finalizado)
        self.assertEqual(self.n.estado, 'fallo_seguridad')
        self.assertFalse(self.n.validacion_cierre_iniciada)

    def test_sensores_obsoletos_abortan(self):
        self.n.tscan = RELOJ.ahora - 1.0
        self.n.paso()
        self.assertEqual(self.n.estado, 'fallo_seguridad')

    def test_publicador_externo_aborta(self):
        self.n.publicar_externo = lambda: True
        self.n.paso()
        self.assertEqual(self.n.estado, 'fallo_seguridad')

    def test_movimiento_durante_cierre_no_confirma(self):
        self.n.paso()
        self.nueva_muestra(v=.01)
        self.assertEqual(self.n.racha_cierre, 1)  # el barrido puede ser válido
        self.assertEqual(self.n.reposo, 0)
        self.assertFalse(self.n.finalizado)

    def test_cli_impide_mover_con_validar(self):
        fuente = (BASE / 'seguimiento_pasillo_n0_dfs.py').read_text(encoding='utf-8')
        self.assertIn("g.add_argument('--validar-cierre-reposo'", fuente)
        self.assertIn('p.add_mutually_exclusive_group()', fuente)
        self.assertIn("if args.mover else None", fuente)


if __name__ == '__main__':
    unittest.main()
