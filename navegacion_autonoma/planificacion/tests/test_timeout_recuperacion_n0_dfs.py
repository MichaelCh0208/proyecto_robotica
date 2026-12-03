import ast
import sys
import unittest
from pathlib import Path

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE))

import seguimiento_pasillo_n0_dfs as seguidor


def obtener_metodo_recuperacion():
    """Extrae el metodo real sin iniciar nodos ROS."""
    codigo = (BASE / "seguimiento_pasillo_n0_dfs.py").read_text()
    arbol = ast.parse(codigo)

    for nodo in ast.walk(arbol):
        if isinstance(nodo, ast.ClassDef) and nodo.name == "Seguimiento":
            for metodo in nodo.body:
                if (
                    isinstance(metodo, ast.FunctionDef)
                    and metodo.name == "procesar_recuperacion"
                ):
                    clase = ast.ClassDef(
                        name="ControladorPrueba",
                        bases=[],
                        keywords=[],
                        body=[metodo],
                        decorator_list=[],
                    )
                    modulo = ast.fix_missing_locations(
                        ast.Module(body=[clase], type_ignores=[])
                    )
                    entorno = {
                        "TIEMPO_RECUPERACION": seguidor.TIEMPO_RECUPERACION
                    }
                    exec(compile(modulo, "<prueba_recuperacion>", "exec"), entorno)
                    return entorno["ControladorPrueba"]

    raise AssertionError("No se encontro procesar_recuperacion")


ControladorPrueba = obtener_metodo_recuperacion()


class ControladorSimulado(ControladorPrueba):
    def __init__(self):
        self.inicio_recuperacion = 100.0
        self.estado = "RECUPERAR_GEOMETRIA"
        self.finalizado = False
        self.motivo = ""
        self.comandos = []
        self.seq_scan = 0
        self.procesado = 0

    def comando(self, v=0.0, w=0.0):
        self.comandos.append((v, w))

    def detener(self, estado, motivo):
        self.comando()
        self.estado = estado
        self.motivo = motivo


class TestTimeoutRecuperacion(unittest.TestCase):

    def test_antes_del_plazo(self):
        nodo = ControladorSimulado()
        nodo.procesar_recuperacion(102.9)

        self.assertFalse(nodo.finalizado)
        self.assertEqual(nodo.estado, "RECUPERAR_GEOMETRIA")
        self.assertEqual(nodo.comandos, [(0.0, 0.0)])

    def test_en_el_limite_exacto(self):
        nodo = ControladorSimulado()
        nodo.procesar_recuperacion(103.0)

        self.assertFalse(nodo.finalizado)
        self.assertEqual(nodo.estado, "RECUPERAR_GEOMETRIA")

    def test_plazo_superado(self):
        nodo = ControladorSimulado()
        nodo.procesar_recuperacion(103.001)

        self.assertTrue(nodo.finalizado)
        self.assertEqual(nodo.estado, "fallo_seguridad")
        self.assertEqual(
            nodo.motivo,
            "Geometria no recuperada en plazo"
        )

    def test_parada_sin_comandos_de_avance(self):
        nodo = ControladorSimulado()
        nodo.procesar_recuperacion(104.0)

        self.assertTrue(nodo.finalizado)
        self.assertGreaterEqual(len(nodo.comandos), 1)
        self.assertTrue(
            all(v == 0.0 and w == 0.0 for v, w in nodo.comandos)
        )


if __name__ == "__main__":
    unittest.main()
