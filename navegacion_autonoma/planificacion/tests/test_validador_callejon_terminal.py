import math
import sys
import unittest
from dataclasses import replace
from pathlib import Path

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE))

from gestion_fallos import Dictamen
from validacion_llegada_ros import PoseReposo
from validador_callejon_terminal import (
    EstadoCallejon, EvidenciaCallejon, FuenteEvidencia, MuestraTerminal,
    validar_callejon_terminal,
)


class Scan:
    range_min = .12
    range_max = 3.5
    angle_min = 0.0
    angle_increment = math.pi / 180.0

    def __init__(self, *, frente=.566, apertura=(), sin_datos=False):
        self.ranges = []
        for deg in range(360):
            rad = math.radians(deg)
            c, s = math.cos(rad), math.sin(rad)
            frontal = frente / c if c > 0 else math.inf
            izq = .4 / s if s > 0 else math.inf
            der = .4 / (-s) if s < 0 else math.inf
            r = min(frontal, izq, der)
            if ('izquierda' in apertura and 65 <= deg <= 80
                    or 'derecha' in apertura and 280 <= deg <= 295):
                r = min(frontal, 2.8)
            if sin_datos and (25 <= deg <= 85 or 275 <= deg <= 335):
                r = float('nan')
            self.ranges.append(float(r))


def evidencia(scan=None, *, sesion='sesion-viva', actual='sesion-viva',
              maniobra='m-1', activa='m-1', ahora=2.6,
              fuente=FuenteEvidencia.SINTETICA, t0=2.0):
    scan = Scan() if scan is None else scan
    muestras = []
    for i in range(5):
        t = t0 + i * .1
        pose = PoseReposo(.2, 0.0, 0.0, 0.0, 0.0, t)
        muestras.append(MuestraTerminal(sesion, scan, t, pose))
    reserva = Dictamen('en_curso', 'esperar', 'activa', activa, 1.0, 20.0)
    return (EvidenciaCallejon(
        sesion, maniobra, 'cierre_frontal_candidato', fuente, t0 + .4, ahora,
        reserva, 1.0, 20.0, PoseReposo(0, 0, 0, 0, 0, 1.0), 1.2,
        tuple(muestras)), actual, activa)


class TestValidadorCallejonTerminal(unittest.TestCase):
    def validar(self, *args, **kwargs):
        e, sesion, maniobra = evidencia(*args, **kwargs)
        return validar_callejon_terminal(e, sesion_actual=sesion,
                                         maniobra_activa_id=maniobra)

    def test_clasifica_callejon_sintetico_sin_autorizar_dfs(self):
        r = self.validar()
        self.assertEqual(r.estado, EstadoCallejon.VALIDADO)
        self.assertEqual(r.salidas, ('atras',))
        self.assertEqual(r.salida_regreso, 'atras')
        self.assertFalse(r.confirmable_dfs)

    def test_callejon_real_requiere_evidencia_de_sesion_actual(self):
        r = self.validar(fuente=FuenteEvidencia.ROS_ACTUAL)
        self.assertEqual(r.estado, EstadoCallejon.VALIDADO)
        self.assertTrue(r.confirmable_dfs)

    def test_frente_inicial_sin_retorno_es_evidencia_explicita(self):
        e, sesion, maniobra = evidencia(fuente=FuenteEvidencia.ROS_ACTUAL)
        e = replace(e, frente_inicio_m=None, frente_inicio_sin_retorno=True)
        r = validar_callejon_terminal(e, sesion_actual=sesion,
                                      maniobra_activa_id=maniobra)
        self.assertEqual(r.estado, EstadoCallejon.VALIDADO)
        self.assertTrue(r.confirmable_dfs)

    def test_frente_inicial_invalido_no_se_trata_como_no_retorno(self):
        e, sesion, maniobra = evidencia(fuente=FuenteEvidencia.ROS_ACTUAL)
        e = replace(e, frente_inicio_m=None, frente_inicio_sin_retorno=False)
        r = validar_callejon_terminal(e, sesion_actual=sesion,
                                      maniobra_activa_id=maniobra)
        self.assertEqual(r.estado, EstadoCallejon.INDETERMINADO)

    def test_rechaza_interseccion_t_con_dos_aperturas(self):
        r = self.validar(Scan(apertura=('izquierda', 'derecha')))
        self.assertEqual(r.estado, EstadoCallejon.APERTURA_LATERAL)

    def test_rechaza_esquina_l_con_apertura_lateral(self):
        r = self.validar(Scan(apertura=('izquierda',)))
        self.assertEqual(r.estado, EstadoCallejon.APERTURA_LATERAL)

    def test_datos_insuficientes_no_equivalen_a_lados_cerrados(self):
        r = self.validar(Scan(sin_datos=True))
        self.assertEqual(r.estado, EstadoCallejon.INDETERMINADO)
        self.assertFalse(r.confirmable_dfs)

    def test_rechaza_sensores_obsoletos(self):
        e, sesion, maniobra = evidencia(ahora=5.0)
        r = validar_callejon_terminal(e, sesion_actual=sesion,
                                      maniobra_activa_id=maniobra)
        self.assertEqual(r.estado, EstadoCallejon.INDETERMINADO)

    def test_rechaza_sesion_y_maniobra_incompatibles(self):
        e, sesion, maniobra = evidencia(sesion='sesion-vieja')
        r = validar_callejon_terminal(e, sesion_actual=sesion,
                                      maniobra_activa_id=maniobra)
        self.assertEqual(r.estado, EstadoCallejon.IDENTIDAD_INCOMPATIBLE)

    def test_rechaza_reserva_vencida(self):
        e, sesion, maniobra = evidencia(ahora=21.0)
        r = validar_callejon_terminal(e, sesion_actual=sesion,
                                      maniobra_activa_id=maniobra)
        self.assertEqual(r.estado, EstadoCallejon.RESERVA_EXPIRADA)

    def test_rechaza_pose_sin_avance_y_deriva_en_reposo(self):
        e, sesion, maniobra = evidencia()
        muestras = list(e.muestras)
        p = muestras[-1].pose
        muestras[-1] = MuestraTerminal(e.sesion_id, muestras[-1].scan, p.recibido_s,
                                       PoseReposo(.22, 0, 0, 0, 0, p.recibido_s))
        e = EvidenciaCallejon(e.sesion_id, e.maniobra_id, e.estado_seguimiento,
            e.fuente, e.instante_terminal_s, e.ahora_s, e.reserva_actual,
            e.inicio_reserva_s, e.limite_reserva_s, e.pose_inicio,
            e.frente_inicio_m, tuple(muestras))
        r = validar_callejon_terminal(e, sesion_actual=sesion,
                                      maniobra_activa_id=maniobra)
        self.assertEqual(r.estado, EstadoCallejon.MOVIMIENTO_INCOMPATIBLE)


if __name__ == '__main__':
    unittest.main()
