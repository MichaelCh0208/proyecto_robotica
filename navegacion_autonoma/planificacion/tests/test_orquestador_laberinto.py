import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from orquestador_laberinto import OrquestadorLaberintoDFS, EvidenciaObjetivo
from reconocimiento_espacial import Centro
from confirmacion_geometrica import ObservacionCruce

class TestLaberinto(unittest.TestCase):
    def setUp(self):
        self.o=OrquestadorLaberintoDFS(sesion_odom='sesion_1')
        self.o.registrar_inicio(Centro(0,0), tiempo_s=0, odometria_reciente=True,
                               robot_detenido=True,entrada_habilitada=True)
    def n0(self):
        p=self.o.proponer(tiempo_s=1,limite_s=20)
        r=self.o.confirmar_llegada(p.id_maniobra,'N0',('frente','izquierda','atras','derecha'),
                                  'atras',Centro(2,0),ObservacionCruce(yaw=0,frente=True,
                                      izquierda=True,atras=True,derecha=True),
                                  tiempo_s=2,controlador_confirma_llegada=True,
                                  robot_detenido_confirmado=True)
        return p,r
    def test_inicio_solo_un_nodo(self):
        nodos,aristas=self.o.registro.grafo_confirmado()
        self.assertEqual(list(nodos),['S']);self.assertFalse(aristas)
        self.assertNotIn('S',[n.id_nodo for n in self.o.reconocedor.nodos])
    def test_inicio_sin_confirmaciones_rechazado(self):
        o=OrquestadorLaberintoDFS(sesion_odom='uno')
        with self.assertRaises(RuntimeError):
            o.registrar_inicio(Centro(0,0),tiempo_s=0,odometria_reciente=True,
                               robot_detenido=False,entrada_habilitada=True)
        self.assertFalse(o.dfs.nodos)
    def test_salida_inicial_no_se_visita_al_proponer(self):
        p=self.o.proponer(tiempo_s=1,limite_s=20)
        self.assertEqual(p.propuesta.origen,'S');self.assertFalse(self.o.dfs.nodos['S'].usadas)
        self.assertFalse(self.o.registro.grafo_confirmado()[1])
    def test_s_a_n0_solo_confirmado(self):
        p,r=self.n0()
        self.assertEqual(r.estado,'llegada_registrada')
        self.assertEqual(self.o.registro.grafo_confirmado()[1],[('S','N0',p.id_maniobra)])
    def test_no_confundir_n0_con_raiz(self):
        self.n0()
        self.assertEqual(self.o.dfs.pila,['S','N0'])
    def test_salir_exige_evidencia_con_misma_sesion(self):
        self.n0()
        p=self.o.proponer(tiempo_s=3,limite_s=20)
        ev=EvidenciaObjetivo(p.id_maniobra,'otra',Centro(3,0),4,'marcador',True)
        with self.assertRaises(RuntimeError):
            self.o.confirmar_salida(ev,tiempo_s=4,controlador_confirma_llegada=True,
                                    robot_detenido_confirmado=True)
        self.assertEqual(self.o.supervisor.estado,'en_curso')
        self.assertNotIn('G',self.o.dfs.nodos)
    def test_no_basta_solo_evento_completada(self):
        self.n0()
        p=self.o.proponer(tiempo_s=3,limite_s=20)
        ev=EvidenciaObjetivo(p.id_maniobra,'sesion_1',Centro(3,0),4,'marcador',False)
        with self.assertRaises(RuntimeError):
            self.o.confirmar_salida(ev,tiempo_s=4,controlador_confirma_llegada=True,
                                    robot_detenido_confirmado=True)
        self.assertFalse(self.o.registro.grafo_confirmado()[1][-1][1]=='G')
    def test_no_basta_sin_reposo(self):
        self.n0();p=self.o.proponer(tiempo_s=3,limite_s=20)
        ev=EvidenciaObjetivo(p.id_maniobra,'sesion_1',Centro(3,0),4,'sensor',True)
        with self.assertRaises(RuntimeError):
            self.o.confirmar_salida(ev,tiempo_s=4,controlador_confirma_llegada=True,
                                    robot_detenido_confirmado=False)
        self.assertNotIn('G',self.o.dfs.nodos)
    def test_salida_confirmada_terminal(self):
        self.n0();p=self.o.proponer(tiempo_s=3,limite_s=20)
        ev=EvidenciaObjetivo(p.id_maniobra,'sesion_1',Centro(3,0),4,'sensor',True)
        r=self.o.confirmar_salida(ev,tiempo_s=4,controlador_confirma_llegada=True,
                                  robot_detenido_confirmado=True)
        self.assertEqual((r.estado,r.accion),('salida_encontrada','solicitar_parada'))
        self.assertEqual(self.o.registro.grafo_confirmado()[1][-1][1],'G')
        self.assertEqual(self.o.proponer(tiempo_s=5,limite_s=20).estado,'salida_encontrada')
    def test_salida_rechaza_fuente_vacia(self):
        self.n0();p=self.o.proponer(tiempo_s=3,limite_s=20)
        ev=EvidenciaObjetivo(p.id_maniobra,'sesion_1',Centro(3,0),4,'',True)
        with self.assertRaises(RuntimeError):
            self.o.confirmar_salida(ev,tiempo_s=4,controlador_confirma_llegada=True,
                                    robot_detenido_confirmado=True)
    def test_regreso_S(self):
        self.n0()
        # Solo se podrá retroceder si el resto de salidas se hallan utilizadas.
        self.o.dfs.nodos['N0'].usadas.update({'frente','izquierda','derecha'})
        p=self.o.proponer(tiempo_s=3,limite_s=20)
        self.assertEqual(p.propuesta.tipo,'retroceder')
        r=self.o.confirmar_regreso_inicio(p.id_maniobra,Centro(0.02,0),tiempo_s=4,
            controlador_confirma_llegada=True,robot_detenido_confirmado=True)
        self.assertEqual(r.estado,'llegada_registrada')
        self.assertEqual(self.o.proponer(tiempo_s=5,limite_s=10).estado,'sin_salida')
    def test_regreso_S_fuera_radio_bloquea(self):
        self.n0();self.o.dfs.nodos['N0'].usadas.update({'frente','izquierda','derecha'})
        p=self.o.proponer(tiempo_s=3,limite_s=20)
        r=self.o.confirmar_regreso_inicio(p.id_maniobra,Centro(1,0),tiempo_s=4,
            controlador_confirma_llegada=True,robot_detenido_confirmado=True)
        self.assertEqual(r.estado,'bloqueado')
        self.assertEqual(self.o.dfs.pila,['S','N0'])
if __name__=='__main__':unittest.main()
