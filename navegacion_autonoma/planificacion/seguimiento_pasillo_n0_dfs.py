#!/usr/bin/env python3
"""Paso 14.3B: prueba supervisada de pasillo tras recuperar paredes de N0.

Usa ecuaciones de Fase 1 y el estimador segmentado experimental, NO instancia ControlPasillo
(ese nodo publica Twist, mientras el puente de este proyecto espera TwistStamped).
No clasifica la geometría final ni registra nodos/aristas DFS.
Por defecto SOLO diagnostico pasivo; --mover permite desplazamiento acotado.
"""
from __future__ import annotations
import argparse
import json
import math
import sys
import time
from collections import deque
from pathlib import Path
from statistics import median

V_AVANCE = 0.030                 # ensayo nuevo, no velocidad nominal de fase 1
V_PRECAUCION = 0.015
W_MAX = 0.12
MAX_AVANCE = 2.20
MAX_TIEMPO = 120.0
UMBRAL_PARADA = 0.55           # detener ANTES de clasificar el extremo
UMBRAL_PERMANENCIA = 0.58  # histéresis experimental; no cambia parada activa
UMBRAL_PRECAUCION = 0.90
UMBRAL_LATERAL = 0.20
MAX_EDAD = 0.70
MAX_DERIVA_LATERAL = 0.12
MAX_DESVIACION_RUMBO = math.radians(12)
MUESTRAS = 5
TIEMPO_RECUPERACION = 3.0  # s en reposo, limite antes de abortar
UMBRAL_REPOSO_V = 0.005
UMBRAL_REPOSO_W = 0.02


def limitar(valor, inferior, superior):
    return min(superior, max(inferior, valor))


def normalizar(rad):
    return (rad + math.pi) % (2 * math.pi) - math.pi


def desplazamiento_local(inicio, actual, rumbo):
    dx, dy = actual[0] - inicio[0], actual[1] - inicio[1]
    return dx * math.cos(rumbo) + dy * math.sin(rumbo), -dx * math.sin(rumbo) + dy * math.cos(rumbo)


def evaluar_medicion(lectura, pose, inicio, *, max_avance=MAX_AVANCE):
    """Comprueba datos físicos; no confunde fallo de sensor con pared."""
    if lectura is None or len(lectura) != 5 or any(not math.isfinite(float(x)) for x in lectura):
        raise ValueError('LiDAR incompleto o no finito')
    ey, et, frontal, izquierda, derecha = map(float, lectura)
    if not all(math.isfinite(float(x)) for x in (*pose, *inicio)):
        raise ValueError('Odometria invalida')
    if frontal <= 0 or min(izquierda, derecha) <= UMBRAL_LATERAL:
        raise ValueError('Separacion frontal/lateral insegura')
    avance, deriva = desplazamiento_local(inicio[:2], pose[:2], inicio[2])
    if avance < -0.03 or avance > max_avance:
        raise ValueError('Limite de avance alcanzado')
    if abs(deriva) > MAX_DERIVA_LATERAL or abs(normalizar(pose[2] - inicio[2])) > MAX_DESVIACION_RUMBO:
        raise ValueError('Deriva odometrica excesiva')
    if abs(ey) > 0.12 or abs(et) > math.radians(15):
        raise ValueError('Error lateral/angular LiDAR excesivo')
    if abs((izquierda + derecha) - 0.80) > 0.20:
        raise ValueError('Paredes no compatibles con pasillo de 0.80 m')
    return {'avance_m': avance, 'deriva_m': deriva, 'ey_m': ey, 'et_rad': et, 'frontal_m': frontal}


def comando_control(ey, et, frontal, izquierda, derecha, corrigiendo):
    """Lógica de Fase 1: theta_obj=clip((Ky/Ktheta)ey,±10°), w=Ktheta(theta_obj-et)."""
    # Valores usados en control_pasillo.py: K_Y=2, K_THETA=1.
    inicio_lateral, fin_lateral = 0.015, 0.005
    inicio_angular, fin_angular = math.radians(2), math.radians(.5)
    if not corrigiendo and (abs(ey) > inicio_lateral or abs(et) > inicio_angular):
        corrigiendo = True
    elif corrigiendo and abs(ey) < fin_lateral and abs(et) < fin_angular:
        corrigiendo = False
    theta_obj = limitar(2.0 * ey, -math.radians(10), math.radians(10))
    w = limitar(theta_obj - et, -W_MAX, W_MAX) if corrigiendo else 0.0
    v = V_PRECAUCION if min(izquierda, derecha) < .27 or frontal < UMBRAL_PRECAUCION else V_AVANCE
    return v, w, corrigiendo


def actualizar_racha_recuperacion(racha, geometria_valida, robot_detenido):
    """Solo cuenta barridos validos consecutivos con odometria en reposo."""
    return racha + 1 if geometria_valida and robot_detenido else 0


def cargar_estimador():
    ruta = Path(__file__).resolve().parent
    sys.path.insert(0, str(ruta))
    from estimador_paredes_n0_dfs import estimar_errores_paredes_detalle
    return estimar_errores_paredes_detalle


def ejecutar(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import TwistStamped

    estimar_errores = cargar_estimador()

    class Seguimiento(Node):
        def __init__(self):
            super().__init__('seguimiento_pasillo_n0_dfs')
            self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10) if args.mover else None
            self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
            self.create_subscription(Odometry, '/odom', self.odom_cb, qos_profile_sensor_data)
            self.scan = None
            self.odom = None
            self.tscan = None
            self.todom = None
            self.seq_scan = 0
            self.procesado = -1
            self.lecturas = deque(maxlen=MUESTRAS)
            self.p0 = None
            self.corrigiendo = False
            self.estado = 'ESPERA_SENSORES'
            self.validacion_cierre_iniciada = False
            self.motivo = ''
            self.racha_cierre = 0
            self.reposo = 0
            self.ultima_odom_reposo = -1
            self.seq_odom = 0
            self.start = time.monotonic()
            self.last_cmd = 0.0
            self.info = None
            self.finalizado = False
            self.last_log = 0.0
            self.inicio_recuperacion = None
            self.racha_recuperacion = 0
            self.rechazos = {}
            self.ultimo_rechazo = None
            self.recuperaciones = 0
            self.eventos_recuperacion = []
        def scan_cb(self, msg):
            self.scan = msg
            self.tscan = time.monotonic()
            self.seq_scan += 1
        def odom_cb(self, msg):
            self.odom = msg
            self.todom = time.monotonic()
            self.seq_odom += 1
        def pose(self):
            p = self.odom.pose.pose.position
            q = self.odom.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return (p.x, p.y, yaw)
        def comando(self, v=0., w=0.):
            if self.pub is None:
                return
            m = TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'base_footprint'
            m.twist.linear.x = float(v)
            m.twist.angular.z = float(w)
            self.pub.publish(m)
        def publicar_externo(self):
            registrados = self.get_publishers_info_by_topic('/cmd_vel')
            esperado = 1 if self.pub else 0
            return len(registrados) != esperado or any(x.node_name != self.get_name() for x in registrados)
        def detener(self, estado, motivo):
            self.comando()
            if estado == 'PARADA_CIERRE':
                # Iniciar validación solo con muestras posteriores a la parada.
                self.reposo = 0
                self.racha_cierre = 0
                self.ultima_odom_reposo = self.seq_odom
            self.estado = estado
            self.motivo = motivo
            self.get_logger().info(f'PARADA: {estado}: {motivo}')
        def registrar_rechazo(self, motivo):
            self.ultimo_rechazo = motivo
            self.rechazos[motivo] = self.rechazos.get(motivo, 0) + 1

        def entrar_recuperacion(self, motivo, now):
            self.comando()
            self.estado = 'RECUPERAR_GEOMETRIA'
            self.motivo = 'Barrido no verificable: ' + motivo
            self.inicio_recuperacion = now
            self.racha_recuperacion = 0
            self.lecturas.clear()
            self.corrigiendo = False
            self.eventos_recuperacion.append({'evento': 'inicio', 'motivo': motivo,
                                                'tiempo_desde_inicio_s': round(now-self.start, 3)})
            self.get_logger().warning(f'RECUPERAR_GEOMETRIA: {motivo}; movimiento detenido')

        def odometria_segura(self, pose):
            if not all(math.isfinite(float(z)) for z in pose):
                raise ValueError('Odometria invalida')
            if self.p0 is None:
                return
            avance, deriva = desplazamiento_local(self.p0[:2], pose[:2], self.p0[2])
            if avance < -0.03 or avance > args.max_avance + .01:
                raise ValueError('Desplazamiento fuera de limites')
            if abs(deriva) > MAX_DERIVA_LATERAL or abs(normalizar(pose[2]-self.p0[2])) > MAX_DESVIACION_RUMBO:
                raise ValueError('Deriva odometrica excesiva')

        def seguridad_bruta(self, scan):
            """Comprobacion de proximidad sin requerir dos rectas ajustables.

            Distancia euclidiana minima en semicirculo frontal y sectores laterales.
            Si no hay datos suficientes, no autoriza retomar movimiento.
            """
            from estimador_paredes_n0_dfs import _rayo
            frontal = [_rayo(scan, a) for a in list(range(0, 91, 5))+list(range(270, 360, 5))]
            validos = [v[0] for v in frontal if v is not None]
            if len(validos) < 8:
                return False, 'barrido_frontal_insuficiente'
            if min(validos) <= UMBRAL_LATERAL:
                return False, 'obstaculo_proximo'
            return True, None

        def procesar_recuperacion(self, now):
            self.comando()
            if now - self.inicio_recuperacion > TIEMPO_RECUPERACION:
                self.detener('fallo_seguridad', 'Geometria no recuperada en plazo')
                self.finalizado = True
                return
            if self.seq_scan == self.procesado:
                return
            self.procesado = self.seq_scan
            seguro, motivo_bruto = self.seguridad_bruta(self.scan)
            if not seguro:
                self.registrar_rechazo(motivo_bruto)
                self.racha_recuperacion = 0
                if motivo_bruto == 'obstaculo_proximo':
                    self.detener('fallo_seguridad', 'Obstaculo demasiado proximo durante recuperacion')
                    self.finalizado = True
                return
            lectura, motivo = estimar_errores(self.scan)
            if lectura is None:
                self.registrar_rechazo(motivo)
                self.racha_recuperacion = 0
                self.lecturas.clear()
                return
            tw = self.odom.twist.twist
            if abs(tw.linear.x) > UMBRAL_REPOSO_V or abs(tw.angular.z) > UMBRAL_REPOSO_W:
                self.racha_recuperacion = 0
                self.lecturas.clear()
                return
            try:
                pose = self.pose()
                self.odometria_segura(pose)
                if self.p0 is not None:
                    evaluar_medicion(lectura, pose, self.p0, max_avance=args.max_avance)
            except (ValueError, TypeError, OverflowError) as err:
                self.detener('fallo_seguridad', str(err))
                self.finalizado = True
                return
            self.lecturas.append(lectura)
            self.racha_recuperacion = actualizar_racha_recuperacion(
                self.racha_recuperacion, True, True)
            if self.racha_recuperacion >= MUESTRAS:
                self.estado = 'SEGUIR_PASILLO'
                self.motivo = 'Geometria recuperada con robot detenido'
                self.inicio_recuperacion = None
                self.recuperaciones += 1
                self.eventos_recuperacion.append({'evento': 'recuperada',
                                                  'tiempo_desde_inicio_s': round(now-self.start, 3)})
                self.get_logger().info('Geometria recuperada; evaluando movimiento en siguiente barrido')
                # No publicar velocidad hasta recibir un NUEVO barrido.
        def paso(self):
            if self.finalizado:
                return
            now = time.monotonic()
            if now - self.start > args.max_segundos:
                self.detener('limite_tiempo', 'Se excedio el tiempo de ensayo')
                self.finalizado = True
                return
            if self.odom is None or self.scan is None:
                self.comando()
                return
            if now - self.todom > MAX_EDAD or now - self.tscan > MAX_EDAD:
                self.detener('fallo_seguridad', 'LiDAR u odometria obsoletos')
                self.finalizado = True
                return
            if self.publicar_externo():
                self.detener('fallo_seguridad', 'Otro publicador /cmd_vel')
                self.finalizado = True
                return
            try:
                self.odometria_segura(self.pose())
            except (ValueError, TypeError, OverflowError) as err:
                self.detener('fallo_seguridad', str(err))
                self.finalizado = True
                return
            if args.validar_cierre_reposo and not self.validacion_cierre_iniciada:
                # No hay publicador en este modo; comprobar antes de entrar al estado real.
                if self.pub is not None:
                    self.detener('fallo_seguridad', 'Modo reposo con publicador activo')
                    self.finalizado = True
                    return
                tw = self.odom.twist.twist
                valores = (tw.linear.x, tw.angular.z)
                if not all(math.isfinite(float(z)) for z in valores):
                    self.detener('fallo_seguridad', 'Velocidad odometrica no finita')
                    self.finalizado = True
                    return
                if abs(tw.linear.x) > UMBRAL_REPOSO_V or abs(tw.angular.z) > UMBRAL_REPOSO_W:
                    self.detener('fallo_seguridad', 'Robot no detenido antes de validar cierre')
                    self.finalizado = True
                    return
                seguro, motivo_bruto = self.seguridad_bruta(self.scan)
                if not seguro:
                    self.detener('fallo_seguridad', 'Proximidad bruta: ' + str(motivo_bruto))
                    self.finalizado = True
                    return
                self.p0 = self.pose()
                self.procesado = self.seq_scan  # no reutilizar el barrido inicial
                self.validacion_cierre_iniciada = True
                self.detener('PARADA_CIERRE', 'Validacion experimental sin publicador; no autoriza movimiento')
                return  # La siguiente iteración necesita un barrido y odometría NUEVOS.
            if self.estado == 'RECUPERAR_GEOMETRIA':
                self.procesar_recuperacion(now)
                return
            if self.estado == 'PARADA_CIERRE':
                self.comando()  # No publica nada en modo validación; pub=None.
                if args.validar_cierre_reposo:
                    tw = self.odom.twist.twist
                    if not all(math.isfinite(float(z)) for z in (tw.linear.x, tw.angular.z)):
                        self.detener('fallo_seguridad', 'Velocidad odometrica no finita')
                        self.finalizado = True
                        return
                    seguro, motivo_bruto = self.seguridad_bruta(self.scan)
                    if not seguro:
                        self.detener('fallo_seguridad', 'Proximidad bruta: ' + str(motivo_bruto))
                        self.finalizado = True
                        return
                    if abs(tw.linear.x) > UMBRAL_REPOSO_V or abs(tw.angular.z) > UMBRAL_REPOSO_W:
                        # No aceptar rachas de sensores durante desplazamiento.
                        self.racha_cierre = 0
                        self.reposo = 0
                if self.seq_scan != self.procesado:
                    self.procesado = self.seq_scan
                    lectura, _ = estimar_errores(self.scan)
                    try:
                        if lectura is None or lectura[2] > UMBRAL_PERMANENCIA:
                            raise ValueError('Frente no persistente')
                        evaluar_medicion(lectura, self.pose(), self.p0)
                        self.racha_cierre += 1
                    except (ValueError, TypeError, OverflowError):
                        self.racha_cierre = 0
                if self.seq_odom != self.ultima_odom_reposo:
                    self.ultima_odom_reposo = self.seq_odom
                    tw = self.odom.twist.twist
                    self.reposo = self.reposo + 1 if abs(tw.linear.x) <= .005 and abs(tw.angular.z) <= .02 else 0
                if self.racha_cierre >= MUESTRAS and self.reposo >= MUESTRAS:
                    self.finalizado = True
                    self.estado = 'cierre_frontal_candidato'
                    self.motivo = 'Frente persistente, dos paredes y reposo; NO clasifica callejon sin salida'
                return
            if self.seq_scan == self.procesado:
                # Mantener ultimo comando solo si datos son recientes; nunca acumular racha.
                return
            self.procesado = self.seq_scan
            seguro, motivo_bruto = self.seguridad_bruta(self.scan)
            if not seguro:
                self.detener('fallo_seguridad', 'Chequeo proximidad: ' + motivo_bruto)
                self.finalizado = True
                return
            lectura, motivo = estimar_errores(self.scan)
            if lectura is None:
                self.registrar_rechazo(motivo)
                if not args.mover:
                    self.detener('diagnostico_pasivo_incompleto', 'Geometria: ' + motivo)
                    self.finalizado = True
                else:
                    self.entrar_recuperacion(motivo, now)
                return
            self.lecturas.append(lectura)
            if len(self.lecturas) < MUESTRAS:
                self.comando()
                return
            pose = self.pose()
            if self.p0 is None:
                tw = self.odom.twist.twist
                if abs(tw.linear.x) > .005 or abs(tw.angular.z) > .02:
                    self.detener('fallo_seguridad', 'El robot no estaba en reposo al iniciar')
                    self.finalizado = True
                    return
                self.p0 = pose
            # El limite normal no es un fallo de seguridad; frenar antes de rebasarlo.
            avance_actual, _ = desplazamiento_local(self.p0[:2], pose[:2], self.p0[2])
            if avance_actual >= args.max_avance - .003:
                self.detener('limite_avance', 'Avance acotado completado')
                self.finalizado = True
                return
            try:
                self.info = evaluar_medicion(lectura, pose, self.p0, max_avance=args.max_avance)
            except (ValueError, TypeError, OverflowError) as err:
                self.detener('fallo_seguridad', str(err))
                self.finalizado = True
                return
            if self.info['frontal_m'] <= UMBRAL_PARADA:
                self.detener('PARADA_CIERRE', 'Proximidad a pared frontal; comprobando persistencia y reposo')
                return
            if not args.mover:
                self.comando()
                self.estado = 'diagnostico_pasivo_correcto'
                self.motivo = 'Dos segmentos laterales compatibles; no se emitieron comandos'
                self.finalizado = True
                return
            ey = median(z[0] for z in self.lecturas)
            et = median(z[1] for z in self.lecturas)
            v, w, self.corrigiendo = comando_control(ey, et, self.info['frontal_m'], lectura[3], lectura[4], self.corrigiendo)
            self.estado = 'SEGUIR_PASILLO'
            self.comando(v, w)
            if now - self.last_log > 2.0:
                self.last_log = now
                self.get_logger().info(f"frente={self.info['frontal_m']:.3f} m; avance={self.info['avance_m']:.3f} m; ey={ey:+.3f}; et={math.degrees(et):+.2f} deg; v={v:.3f}; w={w:+.3f}")

    rclpy.init()
    node = Seguimiento()
    try:
        while rclpy.ok() and not node.finalizado:
            rclpy.spin_once(node, timeout_sec=.05)
            node.paso()
    except KeyboardInterrupt:
        node.detener('interrumpido', 'Ctrl+C')
    finally:
        # Mantener el contexto ROS hasta emitir ceros y permitir entrega al puente.
        if rclpy.ok():
            for _ in range(12):
                node.comando()
                rclpy.spin_once(node, timeout_sec=.05)
        datos = {'tipo': 'seguimiento_pasillo_desde_n0', 'sesion_referencial': args.sesion,
                 'estado': node.estado, 'motivo': node.motivo, 'movimiento_real': args.mover,
                 'modo_validacion_cierre_reposo': args.validar_cierre_reposo,
                 'publica_cmd_vel': node.pub is not None,
                 'odometria_inicio': node.p0,
                 'odometria_final': node.pose() if node.odom else None,
                 'ultima_evaluacion': node.info,
                 'ultimo_rechazo_geometrico': node.ultimo_rechazo,
                 'conteo_rechazos_geometricos': node.rechazos,
                 'recuperaciones': node.recuperaciones,
                 'eventos_recuperacion': node.eventos_recuperacion,
                 'racha_cierre': node.racha_cierre,
                 'muestras_reposo': node.reposo,
                 'registra_nodo_dfs': False, 'registra_arista_dfs': False,
                 'advertencia': 'Cierre frontal candidato NO equivale a callejon sin salida validado.'}
        dest = Path(args.salida)
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_text(json.dumps(datos, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
        print(json.dumps(datos, indent=2, ensure_ascii=False))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    p = argparse.ArgumentParser(description='Seguimiento acotado de pasillo, con formulas de Fase 1 y TwistStamped')
    g = p.add_mutually_exclusive_group()
    g.add_argument('--mover', action='store_true')
    g.add_argument('--diagnostico', action='store_true')
    g.add_argument('--validar-cierre-reposo', action='store_true',
                   help='Ejecuta PARADA_CIERRE sin crear publicador ni mover el robot')
    p.add_argument('--sesion', default='laberinto-005')
    p.add_argument('--salida', required=True)
    p.add_argument('--max-segundos', type=float, default=MAX_TIEMPO)
    p.add_argument('--max-avance', type=float, default=MAX_AVANCE)
    a = p.parse_args()
    if not 0 < a.max_segundos <= MAX_TIEMPO or not 0 < a.max_avance <= MAX_AVANCE:
        p.error('Limites de tiempo o avance invalidos')
    ejecutar(a)


if __name__ == '__main__':
    main()
