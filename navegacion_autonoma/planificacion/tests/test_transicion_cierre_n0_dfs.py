"""Prueba aislada de la transición PARADA_CIERRE usando el método real paso().

No inicia ROS, no crea publicadores y no mueve el robot.
Ejecutar desde la raíz del repositorio mediante unittest discover.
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
    def __init__(self):
        self.ahora = 10.0

    def monotonic(self):
        return self.ahora


RELOJ = Reloj()


def obtener_controlador_aislado():
    """Compila los métodos originales paso/detener, sin instanciar un nodo ROS."""
    fuente = (BASE / 'seguimiento_pasillo_n0_dfs.py').read_text(encoding='utf-8')
    arbol = ast.parse(fuente)
    seguimiento = next(
        n for n in ast.walk(arbol)
        if isinstance(n, ast.ClassDef) and n.name == 'Seguimiento'
    )
    metodos = [
        m for m in seguimiento.body
        if isinstance(m, ast.FunctionDef) and m.name in ('paso', 'detener')
    ]
    if len(metodos) != 2:
        raise RuntimeError('No se encontraron los métodos paso y detener')
    clase = ast.ClassDef(
        name='SeguimientoAislado', bases=[], keywords=[],
        body=metodos, decorator_list=[]
    )
    modulo = ast.fix_missing_locations(ast.Module(body=[clase], type_ignores=[]))
    entorno = {
        'time': RELOJ,
        'args': SimpleNamespace(max_segundos=20.0, max_avance=0.20, mover=False,
                                validar_cierre_reposo=False),
        'MAX_EDAD': controlador.MAX_EDAD,
        'MUESTRAS': controlador.MUESTRAS,
        'UMBRAL_PARADA': controlador.UMBRAL_PARADA,
        'UMBRAL_PERMANENCIA': controlador.UMBRAL_PERMANENCIA,
        'evaluar_medicion': controlador.evaluar_medicion,
        'estimar_errores': lambda scan: (scan.lectura, None),
        'math': math,
    }
    exec(compile(modulo, str(BASE / 'seguimiento_pasillo_n0_dfs.py'), 'exec'), entorno)
    return entorno['SeguimientoAislado'], entorno


class TestTransicionCierre(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.Clase, cls.entorno = obtener_controlador_aislado()

    def setUp(self):
        RELOJ.ahora = 10.0
        self.entorno['args'].max_segundos = 20.0
        self.nodo = self.Clase()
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
        n.scan = SimpleNamespace(lectura=(0.003, 0.01, 0.575, 0.40, 0.40))
        n.pose = lambda: (0.0, 0.0, 0.0)
        n.odometria_segura = lambda pose: None
        n.publicar_externo = lambda: False
        n.comandos = []
        n.comando = lambda v=0.0, w=0.0: n.comandos.append((v, w))
        n.get_logger = lambda: SimpleNamespace(info=lambda *_: None)

    def barrido(self, frente=0.575, lectura_valida=True, v=0.0, w=0.0):
        n = self.nodo
        RELOJ.ahora += 0.15
        n.tscan = RELOJ.ahora
        n.todom = RELOJ.ahora
        n.seq_scan += 1
        n.seq_odom += 1
        n.scan = SimpleNamespace(lectura=(
            (0.003, 0.01, frente, 0.40, 0.40) if lectura_valida else None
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
        RELOJ.ahora = 30.0  # 21 s desde start=9: supera los 20 s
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
