import csv
import math
import os
import sys
import tempfile
import time
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE / 'codigo'))

from ensayo_velocidad_lineal import (
    ControlEnsayoVelocidad, RegistroCSV, autoridad_unica,
    construir_parser, distancia_frontal, geometria_pasillo, validar_scan,
)

try:
    import rclpy
except ImportError:
    rclpy = None


def scan(offset_y=0.0, ranges_override=None):
    count = 360
    angle_min = -math.pi
    increment = 2 * math.pi / count
    range_max = 3.5
    ranges = []
    for index in range(count):
        angle = angle_min + index * increment
        c, s = math.cos(angle), math.sin(angle)
        hits = []
        if s > 1e-8:
            hits.append(((.4-offset_y)/s, 'side'))
        elif s < -1e-8:
            hits.append(((-.4-offset_y)/s, 'side'))
        if abs(c) > 1e-8:
            hits.append(((12.0 if c > 0 else -13.0)/c, 'end'))
        positive = [distance for distance, _ in hits if distance > 0]
        measured = min(positive) if positive else math.inf
        ranges.append(measured if measured <= range_max else math.inf)
    if ranges_override is not None:
        ranges = ranges_override
    return SimpleNamespace(ranges=ranges, angle_min=angle_min,
        angle_increment=increment, range_min=.12, range_max=range_max)


def odom(x=0.0, y=0.0, yaw=0.0, v=0.0, w=0.0):
    return SimpleNamespace(pose=SimpleNamespace(pose=SimpleNamespace(
        position=SimpleNamespace(x=x, y=y),
        orientation=SimpleNamespace(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2)))),
        twist=SimpleNamespace(twist=SimpleNamespace(
            linear=SimpleNamespace(x=v), angular=SimpleNamespace(z=w))))


def listo(engine, start=1.0, count=5):
    s = scan()
    for i in range(count):
        stamp = start + .1*i
        engine.recibir_odom(odom(), stamp, stamp)
        engine.recibir_scan(s, stamp, stamp)
    return start + .1*(count-1)


def refresh(engine, now, x=0.0):
    engine.recibir_scan(scan(), now, now)
    engine.recibir_odom(odom(x=x), now, now)


class TestEnsayoVelocidadLineal(unittest.TestCase):
    def test_default_es_pasivo_y_no_crea_publicador(self):
        args = construir_parser().parse_args([])
        self.assertFalse(args.mover)
        engine = ControlEnsayoVelocidad()
        self.assertEqual(engine.estado, 'DIAGNOSTICO_PASIVO')
        self.assertEqual(engine.tick(1.0), 0.0)
        self.assertFalse(hasattr(engine, 'create_publisher'))
        short = ControlEnsayoVelocidad(max_duracion_s=10.0)
        self.assertEqual(short.tick(10.0), 0.0)
        self.assertEqual(short.estado, 'FINALIZADO')

    @unittest.skipIf(rclpy is None, 'rclpy no está instalado')
    def test_nodo_ros_real_en_modo_pasivo_no_crea_publicador(self):
        from ensayo_velocidad_lineal import _crear_nodo

        os.environ.setdefault('ROS_LOG_DIR', '/tmp/robotica_ros_logs')
        initialized_here = not rclpy.ok()
        if initialized_here:
            rclpy.init(args=None)
        node = None
        try:
            with tempfile.TemporaryDirectory() as tmp:
                args = construir_parser().parse_args([])
                args.csv = str(Path(tmp) / 'passive.csv')
                args.id_prueba = 'passive-test'
                try:
                    node = _crear_nodo(args)()
                    self.assertIsNone(node.publisher)
                    self.assertFalse(node.engine.mover)
                    self.assertEqual(node.engine.tick(time.monotonic()), 0.0)
                finally:
                    if node is not None:
                        node.destroy_node()
                        node._csv.cerrar()
        finally:
            if initialized_here and rclpy.ok():
                rclpy.shutdown()

    def test_limites_de_velocidad_distancia_y_duracion(self):
        for kwargs in ({'max_distancia_m': 2.51}, {'max_duracion_s': 76.0},
                       {'max_duracion_s': 9.0}):
            with self.assertRaises(ValueError):
                ControlEnsayoVelocidad(**kwargs)
        engine = ControlEnsayoVelocidad(perfil='velocidad_006', mover=True)
        ready_at = listo(engine)
        self.assertTrue(engine.preflight_listo(ready_at+.01))
        engine.iniciar(ready_at+.01)
        self.assertEqual(engine.tick(ready_at+.01), .060)

    def test_preflight_requiere_cinco_barridos_distintos_y_frescos(self):
        engine = ControlEnsayoVelocidad(perfil='velocidad_003', mover=True)
        ready_at = listo(engine, count=4)
        self.assertFalse(engine.preflight_listo(ready_at+.01))
        engine.recibir_odom(odom(), ready_at+.1, ready_at)
        engine.recibir_scan(scan(), ready_at+.1, ready_at)
        self.assertEqual(engine.scan_seq, 4)
        self.assertEqual(engine.duplicados_scan, 1)
        self.assertFalse(engine.preflight_listo(ready_at+.1))
        engine.recibir_odom(odom(), ready_at+.2, ready_at+.2)
        engine.recibir_scan(scan(), ready_at+.2, ready_at+.2)
        self.assertTrue(engine.preflight_listo(ready_at+.21))
        self.assertFalse(engine.preflight_listo(ready_at+1.0))

    def test_geometria_reutilizada_y_no_habilita_si_falta_pared(self):
        valid, reason = geometria_pasillo(scan())
        self.assertEqual(reason, '')
        self.assertAlmostEqual(valid.ancho_m, .8, places=3)
        self.assertAlmostEqual(valid.error_lateral_m, 0.0, places=3)
        no_right_wall = scan(ranges_override=[math.inf]*360)
        self.assertIsNone(geometria_pasillo(no_right_wall)[0])

    def test_preflight_rechaza_despeje_frontal_insuficiente(self):
        engine = ControlEnsayoVelocidad(perfil='velocidad_006', mover=True)
        obstructed = scan()
        for index in range(360):
            angle = math.degrees(obstructed.angle_min + index*obstructed.angle_increment) % 360
            if angle <= 5 or angle >= 355:
                obstructed.ranges[index] = 2.0
        for i in range(5):
            stamp = 1.0+i*.1
            engine.recibir_odom(odom(), stamp, stamp)
            engine.recibir_scan(obstructed, stamp, stamp)
        self.assertFalse(engine.preflight_listo(1.41))

    def test_no_retorno_frontal_se_registra_como_limite_y_no_como_medicion(self):
        measured, lower, kind = distancia_frontal(scan())
        self.assertIsNone(measured)
        self.assertEqual(lower, 3.5)
        self.assertEqual(kind, 'sin_retorno_dentro_del_alcance')
        bad = scan(ranges_override=[float('nan')]*360)
        self.assertEqual(validar_scan(bad), (False, 'rango_lidar_nan_o_negativo'))
        self.assertIn('medicion_invalida', distancia_frontal(bad)[2])

    def test_perfiles_de_reduccion_y_parada_secuenciales(self):
        engine = ControlEnsayoVelocidad(perfil='reduccion_006_0015', mover=True,
                                        duracion_fase_s=1.0)
        ready_at = listo(engine)
        engine.iniciar(ready_at+.01)
        t0 = ready_at+.01
        self.assertEqual(engine.tick(t0), .060)
        refresh(engine, t0+1.1)
        self.assertEqual(engine.tick(t0+1.1), .015)
        refresh(engine, t0+2.1)
        self.assertEqual(engine.tick(t0+2.1), 0.0)
        self.assertEqual(engine.estado, 'CONFIRMANDO_REPOSO')

        low = ControlEnsayoVelocidad(perfil='reduccion_0015_cero', mover=True,
                                     duracion_fase_s=1.0)
        ready_at = listo(low)
        low.iniciar(ready_at+.01)
        self.assertEqual(low.tick(ready_at+.01), .015)
        refresh(low, ready_at+1.11)
        self.assertEqual(low.tick(ready_at+1.11), 0.0)

    def test_detencion_por_perdida_de_sensor_distancia_tiempo_y_excepcion(self):
        engine = ControlEnsayoVelocidad(perfil='velocidad_003', mover=True)
        ready_at = listo(engine)
        engine.iniciar(ready_at+.01)
        self.assertEqual(engine.tick(ready_at+.72), 0.0)
        self.assertIn('sensor', engine.motivo)
        self.assertEqual(engine.estado, 'CONFIRMANDO_REPOSO')

        distance = ControlEnsayoVelocidad(perfil='velocidad_003', mover=True,
                                          max_distancia_m=.5)
        t = listo(distance)
        distance.iniciar(t+.01)
        distance.recibir_scan(scan(), t+.1, t+.1)
        distance.recibir_odom(odom(x=.5), t+.1, t+.1)
        self.assertEqual(distance.tick(t+.1), 0.0)
        self.assertIn('distancia', distance.motivo)

        timed = ControlEnsayoVelocidad(perfil='velocidad_003', mover=True,
                                       max_duracion_s=10.0, duracion_fase_s=8.0)
        t = listo(timed)
        timed.iniciar(t+.01)
        refresh(timed, t+5.1)
        self.assertEqual(timed.tick(t+5.1), 0.0)
        self.assertIn('tiempo', timed.motivo)

        timed.solicitar_parada('excepcion:ValueError:prueba', t+5.2)
        self.assertEqual(timed.tick(t+5.3), 0.0)
        self.assertIn('ValueError:prueba', timed.motivo)

    def test_reposo_solo_se_confirma_con_odom_posterior(self):
        engine = ControlEnsayoVelocidad(perfil='parada_006', mover=True)
        ready_at = listo(engine)
        t0 = ready_at+.01
        engine.iniciar(t0)
        engine.solicitar_parada('parada_de_prueba', t0+.1)
        self.assertFalse(engine.stop_confirmada)
        for i in range(1, 6):
            stamp = t0+.1+i*.2
            engine.recibir_scan(scan(), stamp, stamp)
            engine.recibir_odom(odom(), stamp, stamp)
            engine.tick(stamp)
        self.assertTrue(engine.stop_confirmada)
        self.assertEqual(engine.estado, 'PARADA_CONFIRMADA')

    def test_reposo_posterior_usa_odom_fresca_aunque_liDAR_se_haya_perdido(self):
        engine = ControlEnsayoVelocidad(perfil='parada_006', mover=True)
        ready_at = listo(engine)
        t0 = ready_at+.01
        engine.iniciar(t0)
        engine.solicitar_parada('perdida_lidar', t0+.1)
        for i in range(1, 6):
            stamp = t0+.1+i*.2
            engine.recibir_odom(odom(), stamp, stamp)
            engine.tick(stamp)
        self.assertTrue(engine.stop_confirmada)
        self.assertEqual(engine.estado, 'PARADA_CONFIRMADA')

    def test_autoridad_exclusiva(self):
        self.assertTrue(autoridad_unica(['ensayo_velocidad_lineal_pasillo'],
                                        'ensayo_velocidad_lineal_pasillo', 1))
        self.assertFalse(autoridad_unica(['otro'], 'ensayo_velocidad_lineal_pasillo', 1))
        self.assertFalse(autoridad_unica([], 'ensayo_velocidad_lineal_pasillo', 1))
        self.assertFalse(autoridad_unica(['ensayo_velocidad_lineal_pasillo'],
                                         'ensayo_velocidad_lineal_pasillo', 0))

    def test_registro_csv_contiene_relojes_separados_y_muestra(self):
        engine = ControlEnsayoVelocidad(prueba_id='p-1')
        engine.recibir_scan(scan(), 12.0, 1.2)
        engine.recibir_odom(odom(), 12.01, 1.201)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'ensayo.csv'
            with RegistroCSV(path) as recorder:
                recorder.escribir(engine.fila_csv(12.02))
            with path.open(newline='') as stream:
                row = next(csv.DictReader(stream))
            self.assertEqual(row['id_prueba'], 'p-1')
            self.assertEqual(float(row['reloj_monotonico_s']), 12.02)
            self.assertEqual(float(row['tiempo_simulacion_s']), 1.201)
            self.assertEqual(float(row['stamp_scan_s']), 1.2)
            self.assertEqual(row['tipo_evidencia_frontal'],
                             'sin_retorno_dentro_del_alcance')

    def test_escenario_paredes_burger_longitud_y_ancho(self):
        sdf = Path(__file__).resolve().parents[3] / 'escenarios_prueba' / 'pasillo_prueba_velocidad.sdf'
        root = ET.parse(sdf).getroot()
        self.assertEqual(root.get('version'), '1.9')
        self.assertEqual(root.findtext('./world/include/uri'), 'model://turtlebot3_burger')
        self.assertEqual(root.findtext('./world/include/pose'), '0 0 0.01 0 0 0')
        left = root.find('./world/model[@name="pared_izquierda"]/pose').text.split()
        right = root.find('./world/model[@name="pared_derecha"]/pose').text.split()
        size = root.find('./world/model[@name="pared_izquierda"]/link/collision/geometry/box/size').text.split()
        left_inner = float(left[1])-float(size[1])/2
        right_inner = float(right[1])+float(size[1])/2
        self.assertAlmostEqual(left_inner-right_inner, .8)
        terminal = root.find('./world/model[@name="pared_terminal"]/pose').text.split()
        terminal_size = root.find('./world/model[@name="pared_terminal"]/link/collision/geometry/box/size').text.split()
        self.assertAlmostEqual(float(terminal[0])-float(terminal_size[0])/2, 12.0)


if __name__ == '__main__':
    unittest.main()
