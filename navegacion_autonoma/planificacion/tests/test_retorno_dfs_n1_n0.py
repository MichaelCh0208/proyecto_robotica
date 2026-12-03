import math
import sys
import time
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE))

from adaptadores_maniobra import (
    EventoAdaptador, TipoEventoAdaptador, llegada_sintetica,
)
from adaptador_ros_retorno_dfs import (
    AdaptadorROSRetornoDFS, MAX_TIEMPO, salida_robot_a_topologia,
    salidas_robot_a_topologia,
)
from confirmacion_geometrica import ObservacionCruce
from contrato_maniobras_dfs import (
    EvidenciaPreparacion, ManiobraRelativa, rumbos_desde_salidas_relativas,
)
from ejecutor_dfs import EjecutorDFS, EstadoEjecutor
from nodo_ejecutor_ros_dfs import _crear_nodo, construir_parser
from orquestador_dfs import OrquestadorDFS
from reconocimiento_espacial import Centro
from validacion_llegada_ros import PoseReposo


def geometria(yaw=0.0, **flags):
    defaults = dict(frente=True, izquierda=True, atras=True, derecha=True)
    defaults.update(flags)
    return ObservacionCruce(yaw, **defaults)


def odom(x=1.25, y=0.0, yaw=0.0, v=0.0, w=0.0):
    return SimpleNamespace(
        pose=SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=x, y=y),
            orientation=SimpleNamespace(x=0., y=0., z=math.sin(yaw/2),
                                        w=math.cos(yaw/2)))),
        twist=SimpleNamespace(twist=SimpleNamespace(
            linear=SimpleNamespace(x=v), angular=SimpleNamespace(z=w))))


def scan_simple():
    return SimpleNamespace(ranges=[1.0]*360, angle_min=-math.pi,
                           angle_increment=2*math.pi/360,
                           range_min=.05, range_max=3.5)


def scan_terminal_corridor(robot_x=1.25):
    walls = ((-2., .40, 1.8, .40), (-2., -.40, 1.8, -.40),
             (1.8, -.45, 1.8, .45))
    angle_min, increment, sensor_x = -math.pi, 2*math.pi/360, robot_x-.035
    ranges = []
    for i in range(360):
        angle = angle_min+i*increment
        vx, vy = math.cos(angle), math.sin(angle)
        hits = []
        for x1,y1,x2,y2 in walls:
            if abs(x1-x2) < 1e-9:
                if abs(vx) > 1e-9:
                    t=(x1-sensor_x)/vx; y=vy*t
                    if t>0 and min(y1,y2)<=y<=max(y1,y2): hits.append(t)
            elif abs(vy)>1e-9:
                t=y1/vy; x=sensor_x+vx*t
                if t>0 and min(x1,x2)<=x<=max(x1,x2): hits.append(t)
        value=min(hits) if hits else math.inf
        ranges.append(value if value<=3.5 else math.inf)
    return SimpleNamespace(ranges=ranges, angle_min=angle_min,
                           angle_increment=increment, range_min=.05, range_max=3.5)


def grafo_con_n1():
    orq = OrquestadorDFS()
    orq.registrar_raiz('N0', ('frente', 'izquierda', 'atras', 'derecha'),
                       Centro(0., 0.), geometria(), tiempo_s=10.)
    p = orq.proponer(tiempo_s=10., limite_s=120.)
    orq.confirmar_llegada(
        p.id_maniobra, 'N1', ('atras',), 'atras', Centro(1.25, 0.),
        ObservacionCruce(0., frente=False, izquierda=False,
                         atras=True, derecha=False), tiempo_s=11.,
        controlador_confirma_llegada=True, robot_detenido_confirmado=True)
    return orq


def orden_retorno(orq, now=20.0):
    propuesta = orq.proponer(tiempo_s=now, limite_s=120.)
    evidencia = EvidenciaPreparacion(
        sesion_odom='s-retorno', nodo_actual='N1',
        salidas_disponibles=('atras',), rumbo_actual_rad=0.,
        rumbos_salidas_rad=rumbos_desde_salidas_relativas(0., ('atras',)),
        instante_pose_s=now, pose_vigente=True, scan_vigente=True,
        geometria_valida=True, robot_detenido=True)
    return propuesta, evidencia


def preparar_ejecutor_retorno(orq, *, arrival_factory=None):
    proposal, evidence = orden_retorno(orq)
    scan, od = scan_simple(), odom()
    adapter = AdaptadorROSRetornoDFS(
        session_id='s-retorno', rumbo_n0_rad=0., centro_n0=Centro(0., 0.),
        reloj=lambda: 20.1)
    adapter._funciones = (
        lambda *_: None, lambda *_: 0.0, lambda _: 1.5,
        lambda *_: .4, lambda *_: (.4, 0., 20), lambda *_: (.4, 0., 20),
        lambda r, l, width: r is not None and l is not None
            and abs(r[0]+l[0]-width) < .05,
        lambda _: 1.0)
    adapter.recibir_scan(scan, 20.0)
    adapter.recibir_odom(od, 20.0)
    executor = EjecutorDFS(orq, adapter, exigir_sesion_eventos=True)
    assert executor.preparar(proposal, evidence, ahora_s=20.).preparada
    assert executor.ejecutar(evidence, ahora_s=20.001).estado is EstadoEjecutor.EJECUTANDO
    return proposal, evidence, adapter, executor, scan, od


class TestRetornoDFS(unittest.TestCase):
    def test_01_planificador_propone_retroceso_al_padre(self):
        orq = grafo_con_n1()
        result, _ = orden_retorno(orq)
        p = result.propuesta
        self.assertEqual((p.tipo, p.origen, p.destino_esperado),
                         ('retroceder', 'N1', 'N0'))

    def test_02_retorno_usa_una_reserva_nueva(self):
        orq = grafo_con_n1()
        primera = 'dfs-000001'
        p, _ = orden_retorno(orq)
        self.assertNotEqual(p.id_maniobra, primera)
        self.assertEqual(orq.supervisor.estado_actual().id_maniobra, p.id_maniobra)

    def test_03_contrato_clasifica_180_como_retorno(self):
        orq = grafo_con_n1()
        p, e = orden_retorno(orq)
        from contrato_maniobras_dfs import preparar_maniobra
        result = preparar_maniobra(p, orq.supervisor.estado_actual(), e, ahora_s=20.)
        self.assertTrue(result.preparada)
        self.assertIs(result.orden.maniobra_relativa, ManiobraRelativa.RETORNO)

    def test_04_giro_acumula_incrementos_odom(self):
        orq = grafo_con_n1()
        _, _, adapter, _, sc, _ = preparar_ejecutor_retorno(orq)
        adapter.core.estado = 'GIRANDO_180'
        adapter._xy_giro = (1.25, 0.)
        adapter._yaw_giro = adapter._yaw_anterior = 0.
        adapter._sentido_giro = 1
        adapter._t_giro_inicio = 20.
        adapter._odom_id_evaluado = 0
        for i in range(1, 11):
            adapter.recibir_odom(odom(yaw=.32*i), 20.+i*.1)
            adapter.recibir_scan(sc, 20.+i*.1)
            adapter.paso(20.+i*.1)
        self.assertEqual(adapter.core.estado, 'PARADA_POST_180')
        self.assertAlmostEqual(adapter._acumulado, 3.2, places=6)
        self.assertTrue(any(e.tipo is TipoEventoAdaptador.GIRO_COMPLETADO
                            for e in adapter.drenar_eventos()))

    def test_05_giro_bloquea_deriva_traslacional(self):
        orq = grafo_con_n1()
        _, _, adapter, _, sc, _ = preparar_ejecutor_retorno(orq)
        adapter.core.estado = 'GIRANDO_180'
        adapter._xy_giro = (1.25, 0.)
        adapter._yaw_anterior = adapter._yaw_giro = 0.
        adapter._sentido_giro = 1
        adapter._t_giro_inicio = 20.
        adapter.recibir_odom(odom(x=1.31), 20.1)
        adapter.recibir_scan(sc, 20.1)
        _, finished = adapter.paso(20.1)
        self.assertTrue(finished)
        self.assertIn('deriva_traslacional', adapter.core.motivo)

    def test_06_giro_rechaza_espacio_insuficiente(self):
        orq = grafo_con_n1()
        _, _, adapter, _, sc, od = preparar_ejecutor_retorno(orq)
        funcs = list(adapter._funciones); funcs[-1] = lambda _: .29
        adapter._funciones = tuple(funcs)
        adapter.recibir_scan(sc, 20.1); adapter.recibir_odom(od, 20.1)
        _, finished = adapter._paso_pre_giro(20.1)
        self.assertTrue(finished)
        self.assertIn('espacio_insuficiente', adapter.core.motivo)

    def test_07_giro_requiere_geometria_actual_de_paredes(self):
        orq = grafo_con_n1()
        _, _, adapter, _, sc, od = preparar_ejecutor_retorno(orq)
        funcs = list(adapter._funciones); funcs[-2] = lambda *_: False
        adapter._funciones = tuple(funcs)
        adapter.recibir_scan(sc, 20.1); adapter.recibir_odom(od, 20.1)
        _, finished = adapter._paso_pre_giro(20.1)
        self.assertTrue(finished)
        self.assertIn('geometria_de_pasillo', adapter.core.motivo)

    def test_08_giro_posterior_exige_reposo_odom_nuevo(self):
        orq = grafo_con_n1()
        _, _, adapter, _, sc, _ = preparar_ejecutor_retorno(orq)
        adapter.core.estado = 'PARADA_POST_180'
        adapter._t_giro_reposo = 20.0
        adapter._xy_giro = (1.25, 0.)
        adapter._yaw_giro = 0.; adapter._sentido_giro = 1
        for i in range(1, 5):
            adapter.recibir_odom(odom(yaw=math.pi), 20.+i*.2)
            adapter.recibir_scan(sc, 20.+i*.2)
            adapter._paso_post_giro(20.+i*.2)
        self.assertEqual(adapter.core.estado, 'PARADA_POST_180')
        adapter.recibir_odom(odom(yaw=math.pi), 21.1)
        adapter.recibir_scan(sc, 21.1)
        adapter._paso_post_giro(21.1)
        self.assertEqual(adapter.core.estado, 'RECUPERAR_PAREDES')

    def test_09_recupera_referencias_con_barridos_nuevos(self):
        orq = grafo_con_n1()
        _, _, adapter, _, sc, od = preparar_ejecutor_retorno(orq)
        adapter.core.estado = 'RECUPERAR_PAREDES'
        adapter._t_inicio = 20.
        adapter._racha_giro = 0
        for i in range(1, 5):
            adapter.recibir_scan(sc, 20.+i*.1); adapter.recibir_odom(od, 20.+i*.1)
            adapter._paso_recuperar(20.+i*.1)
        self.assertEqual(adapter.core.estado, 'RECUPERAR_PAREDES')
        adapter.recibir_scan(sc, 20.5); adapter.recibir_odom(od, 20.5)
        adapter._paso_recuperar(20.5)
        self.assertEqual(adapter.core.estado, 'BUSCAR_CRUCE')

    def test_10_geometria_fase5_sigue_exigiendo_ambas_paredes_compatibles(self):
        funcs = __import__('adaptador_ros_retorno_dfs')._geometria_fase5()
        right, left, compatible = funcs[4], funcs[5], funcs[6]
        sc = scan_terminal_corridor()
        self.assertIsNotNone(right(sc)); self.assertIsNotNone(left(sc))
        self.assertTrue(compatible(right(sc), left(sc), .8))
        self.assertFalse(compatible(None, left(sc), .8))

    def test_11_detector_inverso_de_bordes_fija_centro(self):
        orq = grafo_con_n1()
        _, _, adapter, _, sc, od = preparar_ejecutor_retorno(orq)
        adapter.core.estado = 'BUSCAR_CRUCE'
        adapter._yaw_retorno = math.pi
        adapter._xy_retorno = (1.25, 0.)
        adapter._avance_inicio = 0.
        adapter._funciones = (
            lambda *_: (.5, 90., 8), lambda _o, _yaw, dx: dx,
            lambda _: 1.5, lambda *_: .4, lambda *_: (.4, 0., 20),
            lambda *_: (.4, 0., 20),
            lambda *_: True, lambda _: 1.0,)
        for i in range(1, 6):
            adapter._scan_id_evaluado = -1
            adapter.seq_scan = i
            adapter.scan = sc
            adapter.odom = od
            adapter._actualizar_bordes((.4, 0., 20), (.4, 0., 20), 20.+i*.1)
        self.assertEqual(adapter.core.estado, 'APROXIMAR')
        self.assertAlmostEqual(adapter._objetivo_centro, .865, delta=.01)

    def test_12_reconocedor_n0_acepta_geometria_centrada_actual(self):
        from test_reconocimiento_cruce_centro import synthetic_scan
        from reconocimiento_cruce_centro import ReconocedorN0EnSesion
        recognizer = ReconocedorN0EnSesion()
        for _ in range(4):
            self.assertFalse(recognizer.observar_scan(
                synthetic_scan(), reposo=True, pose_estable=True)[0])
        ready, diagnostic = recognizer.observar_scan(
            synthetic_scan(), reposo=True, pose_estable=True)
        self.assertTrue(ready, diagnostic)
        self.assertTrue(diagnostic['condiciones']['centrado'])

    def test_13_rotacion_de_aperturas_180_mapea_al_marco_de_n0(self):
        local = ('frente', 'izquierda', 'atras', 'derecha')
        self.assertEqual(salidas_robot_a_topologia(local, math.pi, 0.), local)
        self.assertEqual(salida_robot_a_topologia('atras', math.pi, 0.), 'frente')

    def test_14_ejecutor_valida_llegada_independiente_a_n0(self):
        orq = grafo_con_n1()
        proposal, evidence, adapter, executor, _, _ = preparar_ejecutor_retorno(orq)
        arrival = replace(llegada_sintetica(
            'N0', ('frente', 'izquierda', 'atras', 'derecha'), 'frente',
            Centro(0., 0.), geometria(math.pi), 21.), sesion_id='s-retorno')
        states = tuple(EventoAdaptador(
            proposal.id_maniobra, TipoEventoAdaptador.ESTADO, 21.+i*.01,
            state, session_id='s-retorno')
            for i, state in enumerate(('BUSCAR_CRUCE','APROXIMAR','PARADA_CENTRO')))
        result = executor.procesar_eventos(states + (EventoAdaptador(
            proposal.id_maniobra, TipoEventoAdaptador.COMPLETADA, 21.04,
            'PARADA_CENTRO', llegada=arrival, session_id='s-retorno'),))
        self.assertIs(result.estado, EstadoEjecutor.CONFIRMADO)
        self.assertEqual(result.resultado_orquestador.estado, 'llegada_registrada')

    def test_15_confirmacion_no_duplica_n0_y_actualiza_pila(self):
        orq = grafo_con_n1()
        proposal, _, _, executor, _, _ = preparar_ejecutor_retorno(orq)
        arrival = replace(llegada_sintetica(
            'N0', ('frente','izquierda','atras','derecha'), 'frente',
            Centro(0.,0.), geometria(math.pi), 21.), sesion_id='s-retorno')
        states = tuple(EventoAdaptador(
            proposal.id_maniobra, TipoEventoAdaptador.ESTADO, 21.+i*.01,
            state, session_id='s-retorno') for i,state in enumerate(
                ('BUSCAR_CRUCE','APROXIMAR','PARADA_CENTRO')))
        event = EventoAdaptador(proposal.id_maniobra, TipoEventoAdaptador.COMPLETADA,
            21.04, 'PARADA_CENTRO', llegada=arrival, session_id='s-retorno')
        executor.procesar_eventos(states+(event,))
        self.assertEqual(tuple(orq.dfs.nodos), ('N0','N1'))
        self.assertEqual(orq.dfs.pila, ['N0'])
        self.assertIsNone(orq.dfs.pendiente)

    def test_16_fallo_durante_giro_conserva_n1_y_bloquea(self):
        orq = grafo_con_n1()
        p, _, _, executor, _, _ = preparar_ejecutor_retorno(orq)
        result = executor.procesar_eventos((EventoAdaptador(
            p.id_maniobra, TipoEventoAdaptador.FALLIDA, 20.1,
            detalle='fallo_giro', session_id='s-retorno'),))
        self.assertIs(result.estado, EstadoEjecutor.BLOQUEADO)
        self.assertEqual(orq.dfs.pila, ['N0','N1'])
        self.assertEqual(tuple(orq.dfs.nodos), ('N0','N1'))

    def test_17_fallo_seguimiento_no_confirma_n0(self):
        orq = grafo_con_n1()
        p, _, _, executor, _, _ = preparar_ejecutor_retorno(orq)
        executor.procesar_eventos((EventoAdaptador(
            p.id_maniobra, TipoEventoAdaptador.ESTADO, 20.1,
            'BUSCAR_CRUCE', session_id='s-retorno'),))
        fail = executor.procesar_eventos((EventoAdaptador(
            p.id_maniobra, TipoEventoAdaptador.FALLIDA, 20.2,
            detalle='paredes_perdidas', session_id='s-retorno'),))
        self.assertIs(fail.estado, EstadoEjecutor.BLOQUEADO)
        self.assertNotIn('N0', tuple(orq.dfs.nodos)[1:])

    def test_18_fallo_centrado_no_confirma_n0(self):
        orq = grafo_con_n1()
        p, _, _, executor, _, _ = preparar_ejecutor_retorno(orq)
        executor.procesar_eventos((EventoAdaptador(
            p.id_maniobra, TipoEventoAdaptador.ESTADO, 20.1,
            'BUSCAR_CRUCE', session_id='s-retorno'), EventoAdaptador(
            p.id_maniobra, TipoEventoAdaptador.ESTADO, 20.2,
            'APROXIMAR', session_id='s-retorno')))
        fail = executor.procesar_eventos((EventoAdaptador(
            p.id_maniobra, TipoEventoAdaptador.FALLIDA, 20.3,
            detalle='no_centro', session_id='s-retorno'),))
        self.assertIs(fail.estado, EstadoEjecutor.BLOQUEADO)
        self.assertEqual(orq.dfs.pila, ['N0','N1'])

    def test_19_ejecutor_rechaza_reserva_expirada(self):
        orq = grafo_con_n1()
        proposal, evidence = orden_retorno(orq, 20.)
        adapter = SimpleNamespace(iniciar=lambda *_: self.fail('no iniciar'))
        executor = EjecutorDFS(orq, adapter)
        self.assertTrue(executor.preparar(proposal, evidence, ahora_s=20.).preparada)
        result = executor.ejecutar(evidence, ahora_s=140.)
        self.assertIs(result.estado, EstadoEjecutor.BLOQUEADO)
        self.assertEqual(result.detalle, 'reserva_expirada_o_no_vigente')

    def test_20_ejecutor_rechaza_llegada_incompatible_con_destino(self):
        orq = grafo_con_n1()
        p, _, _, executor, _, _ = preparar_ejecutor_retorno(orq)
        arrival = replace(llegada_sintetica(
            'N2', ('atras',), 'atras', Centro(0.,0.), geometria(math.pi),
            21.), sesion_id='s-retorno')
        states = tuple(EventoAdaptador(p.id_maniobra, TipoEventoAdaptador.ESTADO,
            21.+i*.01, state, session_id='s-retorno') for i,state in enumerate(
                ('BUSCAR_CRUCE','APROXIMAR','PARADA_CENTRO')))
        result = executor.procesar_eventos(states+(EventoAdaptador(
            p.id_maniobra, TipoEventoAdaptador.COMPLETADA, 21.04,
            'PARADA_CENTRO', llegada=arrival, session_id='s-retorno'),))
        self.assertIs(result.estado, EstadoEjecutor.BLOQUEADO)
        self.assertEqual(orq.dfs.pila, ['N0','N1'])

    def test_21_modo_anterior_sigue_siendo_el_predeterminado(self):
        args = construir_parser().parse_args([])
        self.assertEqual(args.modo, 'una_transicion')

    def test_22_limite_de_reserva_individual_no_se_amplia(self):
        self.assertEqual(MAX_TIEMPO, 120.0)
        self.assertEqual(construir_parser().parse_args([]).tiempo_max_global, 240.0)

    def test_23_frescura_de_sensores_es_requerida_antes_de_reservar_retorno(self):
        ok, reason = AdaptadorROSRetornoDFS.validar_preparacion_actual(
            scan_simple(), odom(), 1., 1., 2., .8)
        self.assertFalse(ok)
        self.assertEqual(reason, 'evidencia_retorno_obsoleta')

    @unittest.skipUnless(__import__('importlib').util.find_spec('rclpy'),
                         'rclpy no está instalado')
    def test_24_callback_central_prepara_nueva_reserva_con_adaptador_real(self):
        import rclpy
        from validacion_llegada_ros import PoseReposo

        # Esta prueba crea el nodo en modo pasivo y no crea /cmd_vel.
        initialized = not rclpy.ok()
        if initialized:
            rclpy.init(args=None)
        node = None
        try:
            args = SimpleNamespace(mover=True, modo='ida_vuelta', duracion=120.,
                                   tiempo_max_global=240.)
            node = _crear_nodo(args)()
            orq = grafo_con_n1()
            now = time.monotonic()
            # Alinear el reloj del orquestador con la sesión que va a preparar.
            orq._ultima_hora = now-.01
            node.orq = orq
            node.n1_id = 'N1'
            node.arrivals_confirmed = 1
            node.root_yaw = 0.
            node.root_center = Centro(0.,0.)
            node.root_width_m = .8
            node.pose = PoseReposo(1.25,0.,0.,0.,0.,now)
            node.scan = scan_terminal_corridor()
            node.odom = odom()
            node.tscan = node.todom = now
            node.scan_ok = node.odom_ok = True
            node.scan_frame = node._initial_scan_frame = 'base_scan'
            node.odom_frame = node._initial_odom_frame = 'odom'
            node.recent = lambda _now: True
            node._frames_compatibles = lambda: True
            node._preparar_retorno(now)
            self.assertEqual(node.mode, 'activo_ida_vuelta', node.report)
            self.assertIsInstance(node.adapter, AdaptadorROSRetornoDFS)
            self.assertEqual(node.order.nodo_origen, 'N1')
            self.assertEqual(node.order.propuesta.tipo, 'retroceder')
            self.assertEqual(node.order.propuesta.destino_esperado, 'N0')
            self.assertNotEqual(node.order.id_maniobra, 'dfs-000001')
            self.assertIsNone(node.publisher)
            self.assertEqual(node.arrivals_confirmed, 1)
            commands = []
            node.publisher = SimpleNamespace(publish=commands.append)
            node._autoridad_cmd_vel_ok = lambda: True
            node.root_ready = True
            node.on_timer()
            self.assertEqual(len(commands), 1)
            self.assertEqual(commands[0].twist.linear.x, 0.0)
            self.assertEqual(commands[0].twist.angular.z, 0.0)
        finally:
            if node is not None:
                node.destroy_node()
            if initialized and rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
