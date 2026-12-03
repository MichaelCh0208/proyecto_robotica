import sys
import tempfile
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from orquestador_dfs import OrquestadorDFS
from reconocimiento_espacial import Centro
from confirmacion_geometrica import ObservacionCruce


def obs(yaw=0.0):
    return ObservacionCruce(yaw=yaw, frente=True, izquierda=True, atras=True, derecha=True)


class TestOrquestador(unittest.TestCase):
    def setUp(self):
        self.o = OrquestadorDFS()
        self.o.registrar_raiz('A',['a_B'],Centro(0,0),obs(),tiempo_s=0)

    def iniciar(self):
        return self.o.proponer(tiempo_s=1,limite_s=20)

    def llegar(self,mid,dest='B',salidas=('a_A',),regreso='a_A',pos=(1,0),tiempo=3):
        return self.o.confirmar_llegada(mid,dest,salidas,regreso,Centro(*pos),obs(),
              tiempo_s=tiempo,controlador_confirma_llegada=True,
              robot_detenido_confirmado=True)

    def test_raiz_registrada_en_grafo(self):
        nodos,aristas=self.o.registro.grafo_confirmado()
        self.assertEqual(set(nodos),{'A'}); self.assertEqual(aristas,[])

    def test_no_explorar_sin_raiz(self):
        with self.assertRaises(RuntimeError): OrquestadorDFS().proponer(tiempo_s=1,limite_s=3)

    def test_propuesta_no_modifica_dfs_ni_aristas(self):
        p=self.iniciar()
        self.assertEqual(p.accion,'ejecutar')
        self.assertFalse(self.o.dfs.nodos['A'].usadas)
        self.assertFalse(self.o.registro.grafo_confirmado()[1])

    def test_una_maniobra_por_vez(self):
        self.iniciar()
        with self.assertRaises(RuntimeError): self.o.proponer(tiempo_s=2,limite_s=3)

    def test_giro_parcial_no_dibuja_arista(self):
        p=self.iniciar()
        x=self.o.evento_parcial(p.id_maniobra,'giro_completado',tiempo_s=2)
        self.assertEqual(x.estado,'en_curso')
        self.assertFalse(self.o.registro.grafo_confirmado()[1])

    def test_llegada_completa_crea_arista(self):
        p=self.iniciar(); r=self.llegar(p.id_maniobra)
        self.assertEqual(r.estado,'llegada_registrada')
        self.assertEqual(self.o.dfs.pila,['A','B'])
        self.assertEqual(self.o.registro.grafo_confirmado()[1],[('A','B',p.id_maniobra)])
        self.assertEqual(self.o.supervisor.estado,'libre')

    def test_retroceso_solo_tras_confirmacion(self):
        p=self.iniciar(); self.llegar(p.id_maniobra)
        atras=self.o.proponer(tiempo_s=4,limite_s=20)
        self.assertEqual(atras.propuesta.tipo,'retroceder')
        self.assertEqual(self.o.dfs.pila,['A','B'])
        r=self.llegar(atras.id_maniobra,'A',['a_B'], 'a_B',(0.02,0),tiempo=6)
        self.assertEqual(r.estado,'llegada_registrada')
        self.assertEqual(self.o.dfs.pila,['A'])
        self.assertEqual(self.o.proponer(tiempo_s=7,limite_s=10).estado,'completado')

    def test_exige_confirmacion_fisica(self):
        p=self.iniciar()
        with self.assertRaises(RuntimeError):
            self.o.confirmar_llegada(p.id_maniobra,'B',['a_A'],'a_A',Centro(1,0),obs(),
               tiempo_s=2,controlador_confirma_llegada=False,robot_detenido_confirmado=True)
        self.assertFalse(self.o.dfs.nodos['A'].usadas)
        self.assertEqual(self.o.supervisor.estado,'en_curso')

    def test_identidad_incorrecta_bloquea(self):
        p=self.iniciar()
        r=self.llegar(p.id_maniobra,dest='A',salidas=('a_B',),regreso='a_B',pos=(1,0))
        self.assertEqual((r.estado,r.accion),('bloqueado','solicitar_parada'))
        self.assertFalse(self.o.registro.grafo_confirmado()[1]); self.assertEqual(self.o.dfs.pila,['A'])

    def test_geometria_contraria_bloquea(self):
        p=self.iniciar()
        # Identidad registrada A y geometría contradictoria cerca de su centro.
        r=self.o.confirmar_llegada(p.id_maniobra,'A',['a_B'],'a_B',Centro(0.01,0),
             ObservacionCruce(yaw=0,frente=False,izquierda=False,atras=True,derecha=True),
             tiempo_s=2,controlador_confirma_llegada=True,robot_detenido_confirmado=True)
        self.assertEqual(r.estado,'bloqueado'); self.assertFalse(self.o.registro.grafo_confirmado()[1])

    def test_timeout_bloquea_sin_arista(self):
        p=self.iniciar()
        r=self.o.verificar_tiempo(p.id_maniobra,tiempo_s=21)
        self.assertEqual((r.estado,r.accion),('bloqueado','solicitar_parada'))
        self.assertEqual(self.o.dfs.nodos['A'].usadas,set())
        self.assertFalse(self.o.registro.grafo_confirmado()[1])

    def test_fallo_bloquea_sin_arista(self):
        p=self.iniciar(); r=self.o.fallar(p.id_maniobra,'referencias_perdidas',tiempo_s=2)
        self.assertEqual(r.estado,'bloqueado')
        self.assertIn('parada_solicitada',[e.tipo for e in self.o.registro.eventos])
        self.assertEqual(self.o.dfs.nodos['A'].usadas,set())

    def test_error_en_salidas_no_confirma_y_puede_corregirse(self):
        p=self.iniciar()
        with self.assertRaises(ValueError): self.llegar(p.id_maniobra,salidas=('a_A',),regreso='otro')
        self.assertEqual(self.o.supervisor.estado,'en_curso')
        self.assertFalse(self.o.dfs.nodos['A'].usadas)
        self.assertEqual(self.llegar(p.id_maniobra,tiempo=4).estado,'llegada_registrada')

    def test_exporta_evidencias(self):
        p=self.iniciar(); self.llegar(p.id_maniobra)
        with tempfile.TemporaryDirectory() as d:
            paths=self.o.guardar_evidencias(d)
            self.assertEqual(len(paths),3)
            for path in paths: self.assertTrue(path.exists())
            self.assertIn('A',paths[2].read_text())

    def test_reloj_no_retrocede(self):
        self.iniciar()
        with self.assertRaises(ValueError): self.o.verificar_tiempo(self.o.dfs.pendiente.id_maniobra,tiempo_s=0.5)

    def test_id_maniobra_incorrecto_no_cambia_estado(self):
        self.iniciar()
        with self.assertRaises(ValueError): self.o.confirmar_llegada('otro','B',['a_A'],'a_A',
             Centro(1,0),obs(),tiempo_s=2,controlador_confirma_llegada=True,
             robot_detenido_confirmado=True)
        self.assertEqual(self.o.supervisor.estado,'en_curso')

    def test_limite_invalido_no_deja_propuesta(self):
        with self.assertRaises(ValueError): self.o.proponer(tiempo_s=1,limite_s=-3)
        self.assertIsNone(self.o.dfs.pendiente)
        self.assertEqual(self.o.supervisor.estado,'libre')


if __name__ == '__main__': unittest.main()
