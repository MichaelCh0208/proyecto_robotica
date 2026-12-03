"""Pruebas sin ROS ni movimiento para la corrección de cierre frontal."""
import ast
import sys
import unittest
from pathlib import Path

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE))
import seguimiento_pasillo_n0_dfs as seguidor


def obtener_metodo_detener():
    """Extrae el método real para probarlo sin crear nodos ROS."""
    arbol = ast.parse((BASE / 'seguimiento_pasillo_n0_dfs.py').read_text(encoding='utf-8'))
    for clase in ast.walk(arbol):
        if isinstance(clase, ast.ClassDef) and clase.name == 'Seguimiento':
            metodo = next((m for m in clase.body
                           if isinstance(m, ast.FunctionDef) and m.name == 'detener'), None)
            if metodo is not None:
                modulo = ast.fix_missing_locations(ast.Module(
                    body=[ast.ClassDef(name='ControladorPrueba', bases=[], keywords=[],
                                       body=[metodo], decorator_list=[])],
                    type_ignores=[]))
                entorno = {}
                exec(compile(modulo, '<metodo detener>', 'exec'), entorno)
                return entorno['ControladorPrueba'].detener
    raise AssertionError('No se encontró Seguimiento.detener')


class RobotPrueba:
    detener = obtener_metodo_detener()

    def __init__(self):
        self.comandos = []
        self.estado = 'SEGUIR_PASILLO'
        self.motivo = ''
        self.seq_odom = 20
        self.ultima_odom_reposo = 15
        self.reposo = 4
        self.racha_cierre = 3

    def comando(self, v=0.0, w=0.0):
        self.comandos.append((v, w))

    def get_logger(self):
        class Log:
            def info(self, _):
                pass
        return Log()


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
        codigo = (BASE / 'seguimiento_pasillo_n0_dfs.py').read_text(encoding='utf-8')
        arbol = ast.parse(codigo)
        metodos = [m for c in ast.walk(arbol)
                   if isinstance(c, ast.ClassDef) and c.name == 'Seguimiento'
                   for m in c.body if isinstance(m, ast.FunctionDef) and m.name == 'paso']
        self.assertEqual(len(metodos), 1)
        bloque = ast.get_source_segment(codigo, metodos[0])
        self.assertIn('lectura[2] > UMBRAL_PERMANENCIA', bloque)
        self.assertIn('self.racha_cierre >= MUESTRAS and self.reposo >= MUESTRAS', bloque)
        self.assertIn("self.estado = 'cierre_frontal_candidato'", bloque)


if __name__ == '__main__':
    unittest.main()
