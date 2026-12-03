import math
from types import SimpleNamespace
import sys
import unittest
from unittest.mock import patch
from pathlib import Path

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE))

from reconocimiento_cruce_centro import (
    OFFSET_LIDAR_X, ReconocedorN0EnSesion, centrado_en_robot,
    centro_robot_desde_lidar, evaluar_geometria_cruce_centro,
)
import reconocimiento_cruce_centro as reconocimiento


SEGMENTOS_CRUCE = [
    (-.5, .45, 2.2, .45), (-.5, -.45, 2.2, -.45),
    (2.1, .4, 2.2, 3.), (2.1, -3., 2.2, -.4),
    (3., .4, 3.1, 3.), (3., -3., 3.1, -.4),
    (3., .5, 6.2, .5), (3., -.5, 6.2, -.5),
    (6.2, -.45, 6.2, .45),
    (2.15, 3., 3.05, 3.1), (2.15, -3.1, 3.05, -3.),
]


def synthetic_scan(x=2.59, y=0., range_max=3.5, segmentos=None):
    """Ray cast sintético con el origen LiDAR desplazado desde base_link."""
    walls = SEGMENTOS_CRUCE if segmentos is None else segmentos
    sensor_x = x + OFFSET_LIDAR_X
    ranges = []
    for i in range(360):
        angle = math.radians(i)
        vx, vy = math.cos(angle), math.sin(angle)
        nearest = math.inf
        for x1, y1, x2, y2 in walls:
            if abs(x1 - x2) < 1e-9:
                if abs(vx) < 1e-9:
                    continue
                t = (x1 - sensor_x) / vx
                yy = y + vy * t
                if t > 0 and min(y1, y2) <= yy <= max(y1, y2):
                    nearest = min(nearest, t)
            elif abs(vy) > 1e-9:
                t = (y1 - y) / vy
                xx = sensor_x + vx * t
                if t > 0 and min(x1, x2) <= xx <= max(x1, x2):
                    nearest = min(nearest, t)
        ranges.append(nearest if nearest <= range_max else math.inf)
    return SimpleNamespace(ranges=ranges, angle_min=0.,
                           angle_increment=math.pi / 180.,
                           range_min=.12, range_max=range_max)


class TestReconocimientoCruceDesdeCentro(unittest.TestCase):
    def test_cruce_sdf_desde_x_2_59_con_frente_fuera_de_alcance(self):
        scan = synthetic_scan()
        resultado = evaluar_geometria_cruce_centro(scan)
        self.assertTrue(resultado['valido'], resultado)
        self.assertEqual(resultado['continuidad_frontal'],
                         'sin_retorno_dentro_del_alcance')
        self.assertTrue(resultado['frente_sin_retorno'])
        self.assertIsNone(resultado['frente_m'])
        self.assertTrue(resultado['aperturas_laterales_confirmadas'])
        self.assertTrue(resultado['bordes']['centrado'])
        self.assertAlmostEqual(resultado['bordes']['centro_lidar_xy_m'][0], .045,
                               delta=.025)
        self.assertAlmostEqual(resultado['bordes']['centro_robot_xy_m'][0], .01,
                               delta=.025)

    def test_racha_n0_requiere_cinco_muestras_geometricas_vigentes(self):
        recognizer = ReconocedorN0EnSesion()
        scan = synthetic_scan()
        for _ in range(4):
            listo, detalle = recognizer.observar_scan(
                scan, reposo=True, pose_estable=True)
            self.assertFalse(listo, detalle)
        listo, detalle = recognizer.observar_scan(
            scan, reposo=True, pose_estable=True)
        self.assertTrue(listo, detalle)
        listo, detalle = recognizer.observar_scan(
            scan, reposo=False, pose_estable=True)
        self.assertFalse(listo, detalle)
        self.assertEqual(detalle['condiciones']['reposo'], False)

    def test_estabilidad_geometrica_y_odom_se_reportan_por_separado(self):
        recognizer = ReconocedorN0EnSesion()
        diagnostico = {
            'valido': False, 'aperturas_laterales_confirmadas': True,
            'continuidad_frontal_confirmada': True,
            'bordes': {'validos': True, 'centrado': False,
                       'centro_robot_xy_m': (.03, 0.)},
        }
        with patch.object(reconocimiento, 'evaluar_geometria_cruce_centro',
                          return_value=diagnostico):
            for _ in range(5):
                listo, detalle = recognizer.observar_scan(
                    object(), reposo=True, pose_estable=False)
        condiciones = detalle['condiciones']
        self.assertFalse(listo)
        self.assertFalse(condiciones['centrado'])
        self.assertTrue(condiciones['estabilidad_geometrica'])
        self.assertFalse(condiciones['estabilidad_odom'])
        self.assertFalse(condiciones['estabilidad_pose'])
        self.assertEqual(
            detalle['estabilidad']['motivo'],
            'evaluable_independiente_del_rechazo_de_centrado')

    def test_apertura_frontal_finita_se_distingue_de_no_retorno(self):
        resultado = evaluar_geometria_cruce_centro(synthetic_scan(range_max=5.0))
        self.assertEqual(resultado['continuidad_frontal'],
                         'apertura_frontal_con_retorno_finito')
        self.assertFalse(resultado['frente_sin_retorno'])
        self.assertGreater(resultado['frente_m'], 3.5)

    def test_interseccion_t_no_confirma_apertura_frontal(self):
        walls = SEGMENTOS_CRUCE + [(3., -.5, 3., .5)]
        resultado = evaluar_geometria_cruce_centro(synthetic_scan(segmentos=walls))
        self.assertFalse(resultado['valido'])
        self.assertFalse(resultado['continuidad_frontal_confirmada'])

    def test_geometria_l_con_ramal_lateral_cerrado_no_confirma_cruce(self):
        walls = SEGMENTOS_CRUCE + [(2.1, .3, 3.1, .3)]
        resultado = evaluar_geometria_cruce_centro(synthetic_scan(segmentos=walls))
        self.assertFalse(resultado['valido'])
        self.assertFalse(resultado['aperturas']['izquierda']['apertura_confirmada'])

    def test_centro_fuera_de_tolerancia_no_se_reconoce(self):
        resultado = evaluar_geometria_cruce_centro(synthetic_scan(x=2.49))
        self.assertFalse(resultado['valido'])
        self.assertFalse(resultado['bordes']['centrado'])

    def test_regresion_centrado_con_mediciones_del_segundo_ensayo(self):
        centro_lidar = (.0482747411, .0008121888)
        centro_robot = centro_robot_desde_lidar(centro_lidar)
        self.assertEqual(OFFSET_LIDAR_X, -.035)
        self.assertAlmostEqual(centro_robot[0], .0132747411, places=9)
        self.assertAlmostEqual(centro_robot[1], .0008121888, places=9)
        self.assertTrue(centrado_en_robot(centro_robot))
        self.assertFalse(centrado_en_robot((.0601 + OFFSET_LIDAR_X, 0.)))

    def test_nan_se_clasifica_como_medicion_invalida(self):
        scan = synthetic_scan()
        scan.ranges[0] = math.nan
        resultado = evaluar_geometria_cruce_centro(scan)
        self.assertFalse(resultado['valido'])
        self.assertEqual(resultado['motivo'], 'medicion_lidar_invalida')

    def test_alcance_insuficiente_no_se_convierte_en_medida(self):
        resultado = evaluar_geometria_cruce_centro(
            synthetic_scan(range_max=.8))
        self.assertFalse(resultado['valido'])
        self.assertNotEqual(resultado['continuidad_frontal'],
                            'sin_retorno_dentro_del_alcance')


if __name__ == '__main__':
    unittest.main()
