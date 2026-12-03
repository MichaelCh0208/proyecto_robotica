import math
import sys
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE))

import adaptador_ros_seguimiento_dfs as adaptador_ros
from adaptadores_maniobra import (
    AdaptadorSinteticoDeterminista, EventoAdaptador, TipoEventoAdaptador,
    llegada_sintetica,
)
from confirmacion_geometrica import ObservacionCruce
from contrato_maniobras_dfs import EvidenciaPreparacion
from ejecutor_dfs import EjecutorDFS, EstadoEjecutor
from nodo_ejecutor_ros_dfs import ConfirmadorParada, _crear_nodo
from orquestador_dfs import OrquestadorDFS
from reconocimiento_espacial import Centro


def geometria(yaw=0.0):
    return ObservacionCruce(yaw, frente=True, izquierda=True,
                            atras=True, derecha=True)


def pose_odom(x, v=0.0):
    return SimpleNamespace(
        pose=SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=x, y=0.0),
            orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))),
        twist=SimpleNamespace(twist=SimpleNamespace(
            linear=SimpleNamespace(x=v), angular=SimpleNamespace(z=0.0))))


def funciones_fase4():
    def evaluar(p0, pose, rumbo, frente, distancia, *, max_avance):
        dx, dy = pose[0]-p0[0], pose[1]-p0[1]
        avance = dx*math.cos(rumbo)+dy*math.sin(rumbo)
        lateral = -dx*math.sin(rumbo)+dy*math.cos(rumbo)
        error = math.atan2(math.sin(pose[2]-rumbo), math.cos(pose[2]-rumbo))
        if avance < -0.025 or avance > max_avance:
            raise ValueError('avance_salida_fuera_de_limite')
        if abs(lateral) > .065 or abs(error) > math.radians(8):
            raise ValueError('pose_salida_fuera_de_limite')
        if frente <= .45 or distancia <= .20:
            raise ValueError('distancia_segura_salida_no_cumplida')
        return avance, lateral, error

    def linea(scan):
        return (0.4, 0.0, 20) if scan.tiene_paredes else None

    def compatibles(derecha, izquierda, ancho):
        return (derecha is not None and izquierda is not None
                and abs(derecha[0]+izquierda[0]-ancho) <= .05
                and abs(derecha[1]-izquierda[1]) <= math.radians(5))

    def wrap(a):
        return math.atan2(math.sin(a), math.cos(a))

    return (evaluar, lambda lateral, error: (.013, 0.0), linea, linea,
            compatibles, lambda scan: 1.8-scan.x,
            lambda scan: getattr(scan, 'distancia_minima', .4),
            wrap, lambda ey, et: (0.0, 0.0))


class TestIntegracionCallbackSalidaDFS(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            cls.Nodo = _crear_nodo(SimpleNamespace(mover=True, duracion=90.0))
        except RuntimeError as exc:
            raise unittest.SkipTest(str(exc))

    def _preparar_harness(self, clock):
        sid = 'sesion-sintetica-actual'
        orq = OrquestadorDFS()
        orq.registrar_raiz('N0', ('frente',), Centro(0.0, 0.0),
                           geometria(), tiempo_s=clock[0])
        propuesta = orq.proponer(tiempo_s=clock[0], limite_s=120.0)
        evidencia = EvidenciaPreparacion(
            sid, 'N0', ('frente',), 0.0, {'frente': 0.0}, clock[0],
            True, True, True, True)
        adapter = adaptador_ros.AdaptadorROSSeguimientoFrontal(
            session_id=sid,
            estimador=lambda scan: ((0.0, 0.0, 1.8-scan.x, .4, .4), None),
            autoridad_cmd_vel=lambda: False,
            ancho_pasillo_m=.8,
            reloj=lambda: clock[0])
        scan = SimpleNamespace(
            x=0.0, tiene_paredes=False, ranges=[1.0]*360,
            angle_min=-math.pi, angle_increment=2*math.pi/360,
            range_min=.05, range_max=8.0)
        odom = pose_odom(0.0)
        adapter.recibir_scan(scan, clock[0])
        adapter.recibir_odom(odom, clock[0])
        ejecutor = EjecutorDFS(orq, adapter, exigir_sesion_eventos=True)
        self.assertTrue(ejecutor.preparar(propuesta, evidencia,
                                          ahora_s=clock[0]).preparada)
        self.assertEqual(ejecutor.ejecutar(evidencia,
                                          ahora_s=clock[0]+.001).estado,
                         EstadoEjecutor.EJECUTANDO)

        enviados = []
        fake = SimpleNamespace(
            mode='activo_transicion_unica', active_started_s=clock[0],
            args=SimpleNamespace(mover=True, duracion=90.0),
            transition_finished=False, _detectar_n0=lambda: None,
            recent=lambda _now: True, _frames_compatibles=lambda: True,
            orq=orq, order=ejecutor._orden, adapter=adapter,
            publisher=object(), _autoridad_cmd_vel_ok=lambda: True,
            _publicar_twist=lambda v=0.0, w=0.0: enviados.append((v, w)),
            _publicar_evento=lambda *args: None,
            _published_command_sequence=-1, last_controller_state=None,
            stop_requested=False, stop_requested_s=None, stop_confirmed=False,
            stop_reason='', stopper=ConfirmadorParada(), odom_seq=0,
            session_id=sid, report=None, ejecutor_dfs=ejecutor,
        )
        fake._on_timer_impl = lambda: self.Nodo._on_timer_impl(fake)
        fake._capturar_excepcion = lambda exc, now: self.Nodo._capturar_excepcion(
            fake, exc, now)
        fake._fallar_activo = lambda motivo, now: self.Nodo._fallar_activo(
            fake, motivo, now)
        fake._completar_transicion = lambda now: self._confirmar_sintetico(
            fake, ejecutor, sid, now)
        return fake, adapter, ejecutor, scan, odom, enviados

    def _confirmar_sintetico(self, fake, ejecutor, sid, ahora):
        orden = ejecutor._orden
        llegada = llegada_sintetica(
            'N1', ('atras',), 'atras', Centro(1.25, 0.0), geometria(),
            ahora+.04)
        llegada = replace(llegada, sesion_id=sid)
        eventos = [EventoAdaptador(
            orden.id_maniobra, TipoEventoAdaptador.ESTADO, ahora+i*.01,
            estado, session_id=orden.sesion_odom)
            for i, estado in enumerate(('BUSCAR_CRUCE', 'APROXIMAR',
                                        'PARADA_CENTRO'), start=1)]
        evento_fin = fake.adapter.evento_completado(llegada, ahora+.04)
        resultado = ejecutor.procesar_eventos(tuple(eventos)+(evento_fin,))
        fake.mode = 'completado' if resultado.estado is EstadoEjecutor.CONFIRMADO else 'fallo'
        fake.transition_finished = True
        fake.report = {'resultado': fake.mode,
                       'llegadas_confirmadas': int(resultado.estado is EstadoEjecutor.CONFIRMADO)}

    def _tick(self, fake, adapter, scan, clock, x, tiene_paredes,
              *, frontal=None, ranges_validos=True):
        clock[0] += .1
        scan.x = x
        scan.tiene_paredes = tiene_paredes
        scan.frente_override = frontal
        scan.ranges = ([1.0]*360 if ranges_validos
                       else [float('nan')]*360)
        odom = pose_odom(x)
        adapter.recibir_scan(scan, clock[0])
        adapter.recibir_odom(odom, clock[0])
        fake.odom_seq = adapter.core.seq_odom
        self.Nodo.on_timer(fake)

    def test_callback_adaptador_salen_recuperan_siguen_y_confirman(self):
        clock = [100.0]
        fake, adapter, ejecutor, scan, _, enviados = self._preparar_harness(clock)
        fases = []
        with patch.object(adaptador_ros, '_cargar_geometria_fase4',
                          side_effect=funciones_fase4), \
                patch('nodo_ejecutor_ros_dfs.time.monotonic',
                      side_effect=lambda: clock[0]):
            for _ in range(5):
                self._tick(fake, adapter, scan, clock, 0.0, False)
                fases.append(adapter.core.estado)
            for _ in range(5):
                self._tick(fake, adapter, scan, clock, .50, True)
                fases.append(adapter.core.estado)
            for x in (.54, .58, .62, .66, .70):
                self._tick(fake, adapter, scan, clock, x, True)
                fases.append(adapter.core.estado)
            for _ in range(9):
                self._tick(fake, adapter, scan, clock, .70, True)
                fases.append(adapter.core.estado)
            self.assertTrue(adapter._pasillo_activo)
            self.assertEqual(adapter.core.estado, 'ESPERA_SENSORES')
            self.assertGreater(adapter.core.max_avance, 0.0)
            for x in (.80, .90, 1.00, 1.10, 1.20, 1.25):
                self._tick(fake, adapter, scan, clock, x, True)
                fases.append(adapter.core.estado)
            for _ in range(6):
                self._tick(fake, adapter, scan, clock, 1.25, True)
                fases.append(adapter.core.estado)

        self.assertEqual(fake.mode, 'completado', fake.report)
        self.assertEqual(ejecutor.estado, EstadoEjecutor.CONFIRMADO)
        self.assertIn('SALIR_CRUCE', fases)
        self.assertIn('RECUPERAR_REFERENCIA', fases)
        self.assertIn('REPOSO_TRANSFERENCIA', fases)
        self.assertIn('cierre_frontal_candidato', fases)
        self.assertTrue(any(v > 0 for v, _ in enviados))
        self.assertFalse(adapter.fracaso)

    def test_geometria_fase4_recupera_paredes_despues_de_abandonar_n0(self):
        funciones = adaptador_ros._cargar_geometria_fase4()
        _, _, derecha, izquierda, compatibles, frontal, obstaculo, _, _ = funciones
        paredes = (
            ('h', -.4, -.5, 2.2), ('h', .4, -.5, 2.2),
            ('h', -.4, 3.0, 4.4), ('h', .4, 3.0, 4.4),
            ('v', 2.2, .4, 3.0), ('v', 3.0, .4, 3.0),
            ('v', 2.2, -3.0, -.4), ('v', 3.0, -3.0, -.4),
            ('h', 3.0, 2.2, 3.0), ('h', -3.0, 2.2, 3.0),
            ('v', 4.4, -.4, .4),
        )

        def barrido(x_robot):
            angle_min = -math.pi
            increment = 2*math.pi/360
            sensor_x = x_robot-.035  # extrínseco base_scan del proyecto
            ranges = []
            for i in range(360):
                a = angle_min+i*increment
                c, s = math.cos(a), math.sin(a)
                hits = []
                for tipo, fijo, inicio, fin in paredes:
                    if tipo == 'h' and abs(s) > 1e-8:
                        t = fijo/s
                        x = sensor_x+t*c
                        if t > 0 and min(inicio, fin) <= x <= max(inicio, fin):
                            hits.append(t)
                    elif tipo == 'v' and abs(c) > 1e-8:
                        t = (fijo-sensor_x)/c
                        y = t*s
                        if t > 0 and min(inicio, fin) <= y <= max(inicio, fin):
                            hits.append(t)
                distance = min(hits) if hits else math.inf
                ranges.append(distance if distance <= 3.5 else math.inf)
            return SimpleNamespace(
                ranges=ranges, angle_min=angle_min,
                angle_increment=increment, range_min=.05, range_max=3.5)

        centro = barrido(2.6)
        self.assertIsNone(derecha(centro))
        self.assertIsNone(izquierda(centro))
        self.assertGreaterEqual(frontal(centro), 1.0)
        self.assertGreater(obstaculo(centro), .20)

        fuera = barrido(3.1)
        self.assertTrue(compatibles(derecha(fuera), izquierda(fuera), .8))

    def test_perdida_de_margen_durante_recuperacion_bloquea_transaccion(self):
        clock = [300.0]
        fake, adapter, ejecutor, scan, _, enviados = self._preparar_harness(clock)
        funciones = list(funciones_fase4())
        funciones[5] = lambda s: (s.frente_override if s.frente_override is not None
                                  else 1.8-s.x)
        with patch.object(adaptador_ros, '_cargar_geometria_fase4',
                          return_value=tuple(funciones)), \
                patch('nodo_ejecutor_ros_dfs.time.monotonic',
                      side_effect=lambda: clock[0]):
            for _ in range(5):
                self._tick(fake, adapter, scan, clock, 0.0, False)
            for _ in range(5):
                self._tick(fake, adapter, scan, clock, .50, True)
            self.assertEqual(adapter._salida.fase, 'RECUPERAR_REFERENCIA')
            self._tick(fake, adapter, scan, clock, .52, True, frontal=.30)
        self.assertEqual(fake.mode, 'deteniendo_tras_fallo')
        self.assertEqual(ejecutor.estado, EstadoEjecutor.BLOQUEADO)
        self.assertEqual(enviados[-1], (0.0, 0.0))
        self.assertFalse(fake.transition_finished)

    def test_perdida_de_scan_durante_seguimiento_bloquea_sin_confirmar(self):
        clock = [400.0]
        fake, adapter, ejecutor, scan, _, enviados = self._preparar_harness(clock)
        with patch.object(adaptador_ros, '_cargar_geometria_fase4',
                          side_effect=funciones_fase4), \
                patch('nodo_ejecutor_ros_dfs.time.monotonic',
                      side_effect=lambda: clock[0]):
            for _ in range(5):
                self._tick(fake, adapter, scan, clock, 0.0, False)
            for _ in range(5):
                self._tick(fake, adapter, scan, clock, .50, True)
            for x in (.54, .58, .62, .66, .70):
                self._tick(fake, adapter, scan, clock, x, True)
            for _ in range(9):
                self._tick(fake, adapter, scan, clock, .70, True)
            self.assertTrue(adapter._pasillo_activo)
            self._tick(fake, adapter, scan, clock, .75, True,
                       ranges_validos=False)
        self.assertEqual(fake.mode, 'deteniendo_tras_fallo')
        self.assertEqual(ejecutor.estado, EstadoEjecutor.BLOQUEADO)
        self.assertEqual(enviados[-1], (0.0, 0.0))
        self.assertFalse(fake.transition_finished)

    def test_fallo_geometrico_durante_salida_no_confirma_llegada(self):
        clock = [200.0]
        fake, adapter, ejecutor, scan, _, enviados = self._preparar_harness(clock)
        funcs = list(funciones_fase4())
        funcs[5] = lambda _scan: .30  # below the inherited .45 m frontal margin
        with patch.object(adaptador_ros, '_cargar_geometria_fase4',
                          return_value=tuple(funcs)), \
                patch('nodo_ejecutor_ros_dfs.time.monotonic',
                      side_effect=lambda: clock[0]):
            self._tick(fake, adapter, scan, clock, 0.0, False)
        self.assertEqual(fake.mode, 'deteniendo_tras_fallo')
        self.assertEqual(ejecutor.estado, EstadoEjecutor.BLOQUEADO)
        self.assertEqual(enviados[-1], (0.0, 0.0))
        self.assertNotIn('llegadas_confirmadas', fake.report)
        self.assertIn('distancia_segura_salida_no_cumplida',
                      fake.report['causa_original_fallo'])


if __name__ == '__main__':
    unittest.main()
