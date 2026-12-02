import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from dfs_transaccional import PlanificadorDFSTransaccional, DecisionFinal

class TestTransaccionesDFS(unittest.TestCase):
    def setUp(self):
        self.p=PlanificadorDFSTransaccional()
        self.p.registrar_raiz('A',['a_B','a_C'])

    def _arribo(self, paso, nodo, salidas, regreso):
        self.p.confirmar_llegada(paso.id_maniobra,nodo,salidas,regreso,confirmada=True)

    def test_proponer_no_marca_salida(self):
        paso=self.p.proponer()
        self.assertEqual((paso.tipo,paso.salida),('explorar','a_B'))
        self.assertEqual(self.p.nodos['A'].usadas,set())
        self.assertEqual(self.p.pila,['A'])

    def test_propuesta_duplicada_bloqueada(self):
        self.p.proponer()
        with self.assertRaises(RuntimeError): self.p.proponer()

    def test_confirmacion_explicitamente_requerida(self):
        paso=self.p.proponer()
        with self.assertRaises(RuntimeError):
            self.p.confirmar_llegada(paso.id_maniobra,'B',['a_A'],'a_A',confirmada=False)
        self.assertEqual(self.p.nodos['A'].usadas,set())

    def test_id_erroneo_no_modifica_estado(self):
        self.p.proponer()
        with self.assertRaises(ValueError):
            self.p.confirmar_llegada('otro','B',['a_A'],'a_A',confirmada=True)
        self.assertEqual(self.p.nodos['A'].usadas,set())

    def test_llegada_valida_registra_uso_y_pila(self):
        paso=self.p.proponer(); self._arribo(paso,'B',['a_A'],'a_A')
        self.assertEqual(self.p.nodos['A'].usadas,{'a_B'})
        self.assertEqual(self.p.pila,['A','B'])
        self.assertEqual(self.p.proponer().tipo,'retroceder')

    def test_retroceso_no_desapila_antes_de_llegar(self):
        paso=self.p.proponer(); self._arribo(paso,'B',['a_A'],'a_A')
        vuelta=self.p.proponer()
        self.assertEqual(self.p.pila,['A','B'])
        self._arribo(vuelta,'A',['a_B','a_C'],'a_B')
        self.assertEqual(self.p.pila,['A'])
        self.assertEqual(self.p.proponer().salida,'a_C')

    def test_error_destino_retroceso_deja_transaccion_pendiente(self):
        paso=self.p.proponer();self._arribo(paso,'B',['a_A'],'a_A')
        vuelta=self.p.proponer()
        with self.assertRaises(RuntimeError): self._arribo(vuelta,'C',['a_B'],'a_B')
        self.assertEqual(self.p.pila,['A','B'])
        self.assertEqual(self.p.pendiente,vuelta)

    def test_fallo_bloquea_y_no_visita(self):
        paso=self.p.proponer();self.p.bloquear(paso.id_maniobra,'giro_fallido')
        self.assertEqual(self.p.nodos['A'].usadas,set())
        with self.assertRaises(RuntimeError): self.p.proponer()
        with self.assertRaises(RuntimeError): self._arribo(paso,'B',['a_A'],'a_A')

    def test_cancelacion_solo_sin_movimiento_y_detenido(self):
        paso=self.p.proponer();self.p.bloquear(paso.id_maniobra,'parada_emergencia')
        with self.assertRaises(RuntimeError):
            self.p.descartar_sin_movimiento(paso.id_maniobra,no_hubo_desplazamiento=False,robot_detenido=True)
        self.p.descartar_sin_movimiento(paso.id_maniobra,no_hubo_desplazamiento=True,robot_detenido=True)
        self.assertEqual(self.p.proponer().salida,'a_B')
        self.assertEqual(self.p.nodos['A'].usadas,set())

    def test_id_maniobra_no_se_reutiliza(self):
        p1=self.p.proponer()
        self.p.descartar_sin_movimiento(p1.id_maniobra,no_hubo_desplazamiento=True,robot_detenido=True)
        p2=self.p.proponer()
        self.assertNotEqual(p1.id_maniobra,p2.id_maniobra)

    def test_ciclo_con_regreso(self):
        p=self.p
        x=p.proponer();self._arribo(x,'B',['b_A','b_C'],'b_A')
        x=p.proponer() # B => b_C
        self._arribo(x,'C',['c_B','c_A'],'c_B')
        x=p.proponer() # C => c_A
        self._arribo(x,'A',['a_B','a_C'],'a_C')
        self.assertEqual(p.pila,['A','B','C'])
        x=p.proponer();self.assertEqual((x.tipo,x.salida,x.origen,x.destino_esperado),('retornar_ciclo','a_C','A','C'))
        self._arribo(x,'C',['c_B','c_A'],'c_A')
        x=p.proponer();self.assertEqual(x.tipo,'retroceder')
        self._arribo(x,'B',['b_A','b_C'],'b_C')
        x=p.proponer();self.assertEqual(x.tipo,'retroceder')
        self._arribo(x,'A',['a_B','a_C'],'a_B')
        self.assertIsInstance(p.proponer(),DecisionFinal)

    def test_geometria_inconsistente_no_muta(self):
        paso=self.p.proponer();self._arribo(paso,'B',['a_A'],'a_A')
        vuelta=self.p.proponer()
        with self.assertRaises(RuntimeError): self._arribo(vuelta,'A',['otra'],'otra')
        self.assertEqual(self.p.pila,['A','B'])
        self.assertEqual(self.p.pendiente,vuelta)

    def test_registrar_segunda_raiz_prohibido(self):
        with self.assertRaises(RuntimeError): self.p.registrar_raiz('otro',['x'])

if __name__ == '__main__': unittest.main()
