import unittest
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from dfs_topologico import PlanificadorDFS

class TestDFS(unittest.TestCase):
    def test_dos_ramales_y_retroceso(self):
        p=PlanificadorDFS()
        p.llegada('cruce_A', ['norte','este'])
        self.assertEqual(p.decidir().tipo,'explorar')
        p.llegada('fondo_N', ['sur'], 'sur')
        self.assertEqual(p.decidir().tipo,'retroceder')
        p.llegada('cruce_A', ['norte','este'], 'norte')
        paso=p.decidir()
        self.assertEqual((paso.tipo,paso.salida),('explorar','este'))
        p.llegada('fondo_E', ['oeste'], 'oeste')
        self.assertEqual(p.decidir().tipo,'retroceder')
        p.llegada('cruce_A', ['norte','este'], 'este')
        self.assertEqual(p.decidir().tipo,'completado')

    def test_ciclo_retorna_sin_reexplorar(self):
        p=PlanificadorDFS()
        p.llegada('A', ['hacia_B','hacia_C'])
        p.decidir()
        p.llegada('B', ['a_A','a_C'], 'a_A')
        p.decidir()
        p.llegada('C', ['a_B','a_A'], 'a_B')
        paso=p.decidir()
        self.assertEqual(paso.salida,'a_A')
        p.llegada('A', ['hacia_B','hacia_C'], 'hacia_C')
        self.assertEqual(p.decidir().tipo,'retornar_ciclo')
        p.llegada('C', ['a_B','a_A'], 'a_A')
        self.assertEqual(p.decidir().tipo,'retroceder')
        p.llegada('B', ['a_A','a_C'], 'a_C')
        self.assertEqual(p.decidir().tipo,'retroceder')
        p.llegada('A', ['hacia_B','hacia_C'], 'hacia_B')
        self.assertEqual(p.decidir().tipo,'completado')

    def test_no_decidir_dos_veces_sin_llegada(self):
        p=PlanificadorDFS(); p.llegada('A',['salida'])
        p.decidir()
        with self.assertRaises(RuntimeError):p.decidir()

    def test_rechazar_identidad_inconsistente(self):
        p=PlanificadorDFS(); p.llegada('A',['hacia_B','hacia_C'])
        p.decidir(); p.llegada('B',['a_A','a_C'],'a_A')
        p.decidir()
        with self.assertRaises(RuntimeError):
            p.llegada('A',['salida_distinta'],'salida_distinta')

if __name__=='__main__':unittest.main()
