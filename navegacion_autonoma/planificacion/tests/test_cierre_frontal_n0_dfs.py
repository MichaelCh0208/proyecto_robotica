"""Pruebas sin ROS ni movimiento para la corrección de cierre frontal."""
import ast
import sys
import unittest
from pathlib import Path

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE))
import seguimiento_pasillo_n0_dfs as seguidor
from seguimiento_pasillo_core import SeguimientoPasilloCore


def obtener_metodo_detener():
    """Usa el método real del motor sin construir un nodo ROS."""
    return SeguimientoPasilloCore.detener


class RobotPrueba(SeguimientoPasilloCore):
    detener = obtener_metodo_detener()

    def __init__(self):
        super().__init__(reloj=lambda: 0.0, estimador=lambda _: (None, 'no usado'))
        self.comandos = []
        self.estado = 'SEGUIR_PASILLO'
        self.motivo = ''
        self.seq_odom = 20
        self.ultima_odom_reposo = 15
        self.reposo = 4
        self.racha_cierre = 3

    def comando(self, v=0.0, w=0.0):
        self.comandos.append((v, w))


class TestCierreFrontal(unittest.TestCase):
    def test_umbrales_y_muestras(self):
        self.assertEqual(seguidor.UMBRAL_PARADA, 0.55)
        self.assertEqual(seguidor.UMBRAL_PERMANENCIA, 0.58)
        self.assertEqual(seguidor.MUESTRAS, 5)
        self.assertLess(seguidor.UMBRAL_PARADA, seguidor.UMBRAL_PERMANENCIA)

    def test_entrada_reinicia_contadores_y_evitala_odom_anterior(self):
        robot = RobotPrueba()
        robot.detener('PARADA_CIERRE', 'Prueba')
        self.assertEqual(robot.reposo, 0)
        self.assertEqual(robot.racha_cierre, 0)
        self.assertEqual(robot.ultima_odom_reposo, robot.seq_odom)
        self.assertEqual(robot.comandos, [(0.0, 0.0)])

    def test_fin_por_tiempo_conserva_evidencia(self):
        robot = RobotPrueba()
        robot.detener('limite_tiempo', 'Plazo agotado')
        self.assertEqual(robot.reposo, 4)
        self.assertEqual(robot.racha_cierre, 3)
        self.assertEqual(robot.comandos, [(0.0, 0.0)])

    def test_condicion_de_persistencia_se_aplica_en_parada(self):
        codigo = (BASE / 'seguimiento_pasillo_core.py').read_text(encoding='utf-8')
        arbol = ast.parse(codigo)
        metodos = [m for c in ast.walk(arbol)
                   if isinstance(c, ast.ClassDef) and c.name == 'SeguimientoPasilloCore'
                   for m in c.body if isinstance(m, ast.FunctionDef) and m.name == 'paso']
        self.assertEqual(len(metodos), 1)
        bloque = ast.get_source_segment(codigo, metodos[0])
        self.assertIn('lectura[2] > UMBRAL_PERMANENCIA', bloque)
        self.assertIn('self.racha_cierre >= MUESTRAS and self.reposo >= MUESTRAS', bloque)
        self.assertIn("self.estado = 'cierre_frontal_candidato'", bloque)


if __name__ == '__main__':
    unittest.main()
