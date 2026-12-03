"""Regresiones estructurales: no requiere entorno ROS para importar."""
import ast
from pathlib import Path
import unittest

P = Path(__file__).resolve().parents[1] / 'controlador_aproximacion_ros_dfs.py'

class TestIntegracionCierreSync(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tree = ast.parse(P.read_text(encoding='utf-8'))
        cls.source = P.read_text(encoding='utf-8')

    def test_no_hay_spin_en_finally(self):
        for node in ast.walk(self.tree):
            if isinstance(node, ast.Try):
                for inner in node.finalbody:
                    self.assertFalse(any(isinstance(x, ast.Call) and
                        isinstance(x.func, ast.Attribute) and x.func.attr == 'spin_once'
                        for x in ast.walk(inner)))

    def test_sincronizacion_se_invoca_desde_main(self):
        main = next(n for n in self.tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
        self.assertTrue(any(isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and
                            n.func.attr == 'sincronizar_receptores' for n in ast.walk(main)))

    def test_ros_no_instala_su_manejador_signal(self):
        self.assertIn('SignalHandlerOptions.NO', self.source)

    def test_reserva_se_valida_antes_de_spin(self):
        self.assertIn('validar_reserva_antes_de_mover(', self.source)
        self.assertLess(self.source.index('validar_reserva_antes_de_mover(', self.source.index('def main():')),
                        self.source.index('rclpy.spin_once(', self.source.index('def main():')))

    def test_publicador_rechaza_contexto_cerrado(self):
        metodo = next(n for n in self.tree.body if isinstance(n, ast.ClassDef) for n in n.body
                      if isinstance(n, ast.FunctionDef) and n.name == 'emitir')
        self.assertTrue(any(isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and
                            n.func.attr == 'ok' for n in ast.walk(metodo)))

if __name__ == '__main__':
    unittest.main()
