"""Pruebas offline de políticas puras del nodo ROS DFS."""
import sys
import unittest
import time
import os
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE))

from eventos_maniobra import EventoManiobra
from nodo_ejecutor_ros_dfs import (
    ConfirmadorParada, ReconocedorN0EnSesion, autoridad_unica,
    debe_crear_publicador, limite_temporal_activo_vencido,
    limite_temporal_aplica, parada_no_verificable_vencida,
    estado_confirmacion_parada, referencia_n0_congelada,
)
from seguimiento_pasillo_core import MUESTRAS
import reconocimiento_cruce_centro as reconocimiento

try:
    import rclpy
except ImportError:
    rclpy = None


class TestNodoEjecutorROSDFS(unittest.TestCase):
    def test_modo_pasivo_no_crea_publicador(self):
        self.assertFalse(debe_crear_publicador(False))
        self.assertTrue(debe_crear_publicador(True))

    def test_referencia_n0_se_congela_una_vez_reconocida(self):
        self.assertFalse(referencia_n0_congelada(False))
        self.assertTrue(referencia_n0_congelada(True))

    def test_limite_temporal_activo_es_efectivo(self):
        self.assertFalse(limite_temporal_activo_vencido(10., 19.9, 10.))
        self.assertTrue(limite_temporal_activo_vencido(10., 20., 10.))
        self.assertTrue(limite_temporal_activo_vencido(None, 20., 10.))

    def test_limite_activo_incluye_preflight_y_espera_de_n0(self):
        self.assertTrue(limite_temporal_aplica('activo_preflight'))
        self.assertTrue(limite_temporal_aplica('activo_espera_puente'))
        self.assertTrue(limite_temporal_aplica('activo_transicion_unica'))
        self.assertFalse(limite_temporal_aplica('pasivo'))

    def test_exige_publicador_unico_propietario_y_puente(self):
        self.assertTrue(autoridad_unica(('ejecutor_autonomo_dfs',),
                                        'ejecutor_autonomo_dfs', 1))
        self.assertFalse(autoridad_unica(('otro',), 'ejecutor_autonomo_dfs', 1))
        self.assertFalse(autoridad_unica(('ejecutor_autonomo_dfs', 'otro'),
                                         'ejecutor_autonomo_dfs', 1))
        self.assertFalse(autoridad_unica(('ejecutor_autonomo_dfs',),
                                         'ejecutor_autonomo_dfs', 0))

    def test_n0_requiere_racha_de_evidencia_actual_completa(self):
        detector = ReconocedorN0EnSesion()
        diagnostico = {
            'valido': True, 'aperturas_laterales_confirmadas': True,
            'continuidad_frontal_confirmada': True,
            'bordes': {'validos': True, 'centrado': True,
                       'centro_local_xy_m': (0., 0.),
                       'centro_robot_xy_m': (0., 0.)},
        }
        with patch.object(reconocimiento, 'evaluar_geometria_cruce_centro',
                          return_value=diagnostico):
            for _ in range(MUESTRAS - 1):
                listo, _ = detector.observar_scan(
                    object(), reposo=True, pose_estable=True)
                self.assertFalse(listo)
            self.assertTrue(detector.observar_scan(
                object(), reposo=True, pose_estable=True)[0])
            self.assertFalse(detector.observar_scan(
                object(), reposo=False, pose_estable=True)[0])
        self.assertEqual(detector.racha, 0)

    def test_parada_requiere_odom_fresca_posterior_y_racha_completa(self):
        stop = ConfirmadorParada()
        stop.iniciar(10)
        self.assertFalse(stop.observar(10, 0.0, 0.0, 2.0, 2.0))
        self.assertFalse(stop.observar(11, 0.0, 0.0, 1.0, 2.0))
        for seq in range(12, 12 + MUESTRAS - 1):
            self.assertFalse(stop.observar(seq, 0.0, 0.0, 2.0, 2.0))
        self.assertTrue(stop.observar(11 + MUESTRAS, 0.0, 0.0, 2.0, 2.0))

    def test_perdida_odom_mantiene_parada_pendiente_y_recuperacion_confirma(self):
        stop = ConfirmadorParada()
        stop.iniciar(4)
        # Sin muestras nuevas de odometría por pérdida del canal no hay
        # confirmación, aunque se sigan solicitando comandos cero.
        self.assertFalse(stop.confirmada)
        self.assertFalse(parada_no_verificable_vencida(10.0, 11.99))
        for seq in range(5, 5 + MUESTRAS):
            confirmado = stop.observar(seq, 0.0, 0.0, 11.0 + seq / 100,
                                       11.0 + seq / 100)
        self.assertTrue(confirmado)
        self.assertTrue(stop.confirmada)

    def test_vencimiento_de_parada_no_confirma_reposo(self):
        stop = ConfirmadorParada()
        stop.iniciar(8)
        self.assertEqual(estado_confirmacion_parada(False, 20.0, 21.9),
                         'pendiente')
        self.assertTrue(parada_no_verificable_vencida(20.0, 22.0))
        self.assertEqual(estado_confirmacion_parada(False, 20.0, 22.0),
                         'no_verificable')
        self.assertFalse(stop.confirmada)
        self.assertEqual(stop.racha, 0)
        self.assertEqual(estado_confirmacion_parada(True, 20.0, 22.0),
                         'confirmada')

    def test_excepcion_en_callback_activo_bloquea_y_verifica_parada_sin_reintento(self):
        from nodo_ejecutor_ros_dfs import _crear_nodo

        ClaseNodo = _crear_nodo(SimpleNamespace(mover=True, duracion=90.0))

        class AdaptadorFalla:
            def __init__(self):
                self.core = SimpleNamespace(command_sequence=0, estado='SEGUIR_PASILLO')
                self.llamadas_paso = 0

            def paso(self, _):
                self.llamadas_paso += 1
                raise ValueError('fallo_inyectado_en_paso')

            def parada_emergencia(self, ahora, motivo):
                return ('fallida', ahora, motivo)

        class OrquestadorVivo:
            def verificar_tiempo(self, *_args, **_kwargs):
                return SimpleNamespace(estado='en_curso')

            supervisor = SimpleNamespace(
                estado_actual=lambda: SimpleNamespace(estado='bloqueado'))

        adaptador = AdaptadorFalla()
        executor = SimpleNamespace(eventos=[])
        executor.procesar_eventos = lambda eventos: executor.eventos.extend(eventos)
        publicados = []
        ahora = [20.0]
        fake = SimpleNamespace(
            mode='activo_transicion_unica', active_started_s=10.0,
            args=SimpleNamespace(mover=True, duracion=90.0),
            transition_finished=False, started_at=0.0,
            _detectar_n0=lambda: None,
            recent=lambda _now: True, _frames_compatibles=lambda: True,
            orq=OrquestadorVivo(), order=SimpleNamespace(id_maniobra='m-1'),
            adapter=adaptador, publisher=object(),
            _autoridad_cmd_vel_ok=lambda: True,
            _publicar_twist=lambda v=0.0, w=0.0: publicados.append((v, w)),
            _publicar_evento=lambda *args: None,
            ejecutor_dfs=executor, _published_command_sequence=-1,
            stop_reason='', stop_requested=False, stop_requested_s=None,
            stop_confirmed=False, odom_seq=0, session_id='s-1',
            stopper=ConfirmadorParada(), report=None,
            get_logger=lambda: SimpleNamespace(error=lambda *_: None),
            _terminar_sin_movimiento=lambda motivo: setattr(fake, 'report', {
                'resultado': 'fallo', 'motivo': motivo}),
        )
        fake.stopper.iniciar(0)
        fake._on_timer_impl = lambda: ClaseNodo._on_timer_impl(fake)
        fake._capturar_excepcion = lambda exc, now: ClaseNodo._capturar_excepcion(
            fake, exc, now)
        fake._fallar_activo = lambda motivo, now: ClaseNodo._fallar_activo(
            fake, motivo, now)
        with patch('nodo_ejecutor_ros_dfs.time.monotonic',
                   side_effect=lambda: ahora[0]):
            ClaseNodo.on_timer(fake)
            self.assertEqual(fake.mode, 'deteniendo_tras_fallo')
            self.assertIn('fallo_inyectado_en_paso',
                          fake.report['causa_original_fallo'])
            self.assertEqual(executor.eventos[0][0], 'fallida')
            self.assertEqual(publicados, [(0.0, 0.0)])

            # El callback de parada no vuelve a llamar adapter.paso.
            ahora[0] = 20.1
            ClaseNodo.on_timer(fake)
            self.assertEqual(adaptador.llamadas_paso, 1)
            self.assertEqual(publicados[-1], (0.0, 0.0))
            self.assertFalse(fake.transition_finished)

            for seq in range(1, MUESTRAS + 1):
                muestra_t = 20.1 + seq * .01
                fake.stop_confirmed = fake.stopper.observar(
                    seq, 0.0, 0.0, muestra_t, muestra_t)
            ahora[0] = 20.2
            ClaseNodo.on_timer(fake)
        self.assertEqual(fake.mode, 'fallo_detencion_confirmada')
        self.assertTrue(fake.report['parada_fisica_confirmada'])
        self.assertEqual(adaptador.llamadas_paso, 1)

    @unittest.skipIf(rclpy is None, 'rclpy no está instalado')
    def test_logger_ros_acepta_cambios_de_severidad_y_no_interrumpe_recuperacion(self):
        from nodo_ejecutor_ros_dfs import _crear_nodo
        from seguimiento_pasillo_core import SeguimientoPasilloCore
        import math

        os.environ.setdefault('ROS_LOG_DIR', '/tmp/robotica_ros_logs')
        inicializo_aqui = not rclpy.ok()
        if inicializo_aqui:
            rclpy.init(args=None)
        nodo = None
        try:
            ClaseNodo = _crear_nodo(SimpleNamespace(mover=False, duracion=90.0))
            nodo = ClaseNodo()
            nodo._registrar_log_adaptador('info', 'regresion_info_1')
            nodo._registrar_log_adaptador('warning', 'regresion_warning_1')
            nodo._registrar_log_adaptador('info', 'regresion_info_2')
            nodo._registrar_log_adaptador('warning', 'regresion_warning_2')
            nodo._registrar_log_adaptador('error', 'regresion_error_1')

            scan = SimpleNamespace(ranges=[1.0] * 360, angle_min=-math.pi,
                angle_increment=2 * math.pi / 360, range_min=.05, range_max=8.0)
            odom = SimpleNamespace(pose=SimpleNamespace(pose=SimpleNamespace(
                position=SimpleNamespace(x=0.0, y=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))),
                twist=SimpleNamespace(twist=SimpleNamespace(
                    linear=SimpleNamespace(x=0.0), angular=SimpleNamespace(z=0.0))))
            core = SeguimientoPasilloCore(
                mover=True, reloj=lambda: 0.0,
                estimador=lambda _scan: ((0.0, 0.0, 2.0, .4, .4), None),
                log=nodo._registrar_log_adaptador)
            core.p0 = (0.0, 0.0, 0.0)
            core.entrar_recuperacion('pared_izquierda_pocos_puntos', 1.0)
            for i in range(1, 6):
                now = 1.0 + i * .05
                core.recibir_scan(scan, now)
                core.recibir_odom(odom, now)
                core.procesar_recuperacion(now)
            self.assertEqual(core.estado, 'SEGUIR_PASILLO')
            self.assertEqual(core.recuperaciones, 1)
            self.assertEqual(core.racha_recuperacion, 5)
            with self.assertRaises(ValueError):
                nodo._registrar_log_adaptador('critical', 'nivel_no_admitido')
        finally:
            if nodo is not None:
                nodo.destroy_node()
            if inicializo_aqui and rclpy.ok():
                rclpy.shutdown()

    def test_evento_emitido_incluye_sesion_y_maniobra(self):
        import json
        evento = EventoManiobra('m-1', 'estado', 'SEGUIR_PASILLO', 3.0,
                                session_id='sesion-a')
        payload = json.loads(evento.serializar())
        self.assertEqual(payload['session_id'], 'sesion-a')
        self.assertEqual(payload['id_maniobra'], 'm-1')

    @unittest.skipIf(rclpy is None, 'rclpy no está instalado')
    def test_preparacion_pasiva_preserva_propiedad_executor_de_rclpy(self):
        from confirmacion_geometrica import ObservacionCruce
        from ejecutor_dfs import EjecutorDFS
        from nodo_ejecutor_ros_dfs import _crear_nodo
        from reconocimiento_espacial import Centro
        from validacion_llegada_ros import PoseReposo

        inicializo_aqui = not rclpy.ok()
        if inicializo_aqui:
            rclpy.init(args=None)
        nodo = None
        try:
            ClaseNodo = _crear_nodo(SimpleNamespace(mover=False, duracion=15.0))
            nodo = ClaseNodo()
            ahora = time.monotonic()
            nodo.root_ready = True
            nodo.root_center = Centro(0.0, 0.0)
            nodo.root_yaw = 0.0
            nodo.root_geometry = ObservacionCruce(
                0.0, frente=True, izquierda=True, atras=True, derecha=True)
            nodo.scan = object()
            nodo.odom = object()
            nodo.scan_ok = nodo.odom_ok = True
            nodo.tscan = nodo.todom = ahora
            nodo.scan_frame, nodo.odom_frame = 'base_scan', 'odom'
            nodo._initial_scan_frame, nodo._initial_odom_frame = 'base_scan', 'odom'
            nodo.pose = PoseReposo(0.0, 0.0, 0.0, 0.0, 0.0, ahora)

            self.assertTrue(nodo._preparar_transicion(ahora))
            self.assertIsInstance(nodo.ejecutor_dfs, EjecutorDFS)
            self.assertIsNone(nodo.executor)
            self.assertIsNone(nodo.publisher)
            self.assertEqual(nodo.mode, 'pasivo_orden_preparada')
        finally:
            if nodo is not None:
                nodo.destroy_node()
            if inicializo_aqui and rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
