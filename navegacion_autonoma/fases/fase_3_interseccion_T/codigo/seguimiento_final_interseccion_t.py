#!/usr/bin/env python3
"""Ensayo incremental: aproximación a T, giro de 90 grados y recuperación del ramal.

No conoce pose global de Gazebo ni usa coordenadas de paredes del archivo SDF.
--diagnostico (defecto): análisis pasivo sin /cmd_vel.
--mover --hasta centro: avanza hasta el centro sin girar.
--mover --hasta giro --direccion izquierda|derecha: gira y se detiene.
--mover --hasta recuperacion --direccion izquierda|derecha: recupera el centrado
  del ramal seleccionado y se detiene. No avanza hasta su pared terminal.
--mover --hasta final --direccion izquierda|derecha: sigue el ramal y para ante la pared final.

Requiere /scan, /odom y /cmd_vel (TwistStamped, como fase 2).
Este es un experimento en el escenario T con pared frontal, no un
navegador general para cruces ni una garantía de seguridad física.
"""
import argparse
import csv
import math
import statistics
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from diagnostico_interseccion_t import estimar_t, N_COINCIDENCIAS
from geometria_l import OFFSET_LIDAR_X, velocidad_angular, velocidad_de_giro_relativo, wrap
from soporte_integracion.detector_aperturas_v2 import EstadoLado, analizar_lado, lectura_frontal
from soporte_integracion.recuperacion_pasillo_l_v2 import (
    recta_pared_derecha, recta_pared_izquierda, distancia_pared_izquierda, paredes_compatibles,
)

# Parámetros de primer ensayo. No son tolerancias calibradas estadísticamente.
V_PASILLO = 0.040
V_APROX = 0.020
V_CERCA = 0.012
MAX_W = 0.20
ANCHO_ESPERADO_MIN = 0.70
ANCHO_ESPERADO_MAX = 0.90
TOL_CENTRADO_PREVIO = 0.025
TOL_RUMBO_PREVIO = math.radians(3)
TOL_ANGULO_CONTROL = math.radians(12)
TOL_CENTRADO_MAX = 0.09
TOL_DESVIO_ODOM = 0.06
TOL_RUMBO_ODOM = math.radians(8)
TOL_PARADA = 0.025
MARGEN_FRONTAL_MIN = 0.33  # distancia LiDAR a pared frontal; hard stop
DISTANCIA_LIBRE_MIN = 0.20  # lectura de obstáculos válida; no confundir con alcance máximo
MAX_EDAD = 0.8
MAX_ARRANQUE = 12.0
MAX_EJECUCION = 360.0
MAX_AVANCE_TRAS_PERDIDA = 0.55
CONFIRMACION_CENTRADO = 5
REPOSO_FINAL = 0.8
# Condiciones conservadoras para giro in situ, a validar en Gazebo.
MIN_LIBRE_GIRO = 0.30
MIN_FRONTAL_GIRO = 0.38
MAX_GIRO_TIEMPO = 15.0
CONFIRMAR_GIRO_BARRIDOS = 5
MAX_DESVIO_CENTRO_GIRO = 0.060
MAX_CAMBIO_POS_DURANTE_GIRO = 0.045
TOL_REPOSO_V = 0.005
TOL_REPOSO_W = 0.02
# Recuperación: umbrales iniciales experimentales, por validar en Gazebo.
V_RECUP = 0.025
V_RECUP_PRECAUCION = 0.0125
MAX_W_RECUP = 0.20
ANCHO_RAMA_NOMINAL = 0.80   # Solo para el mundo T actual, no mapa del controlador
N_CALIBRAR_RECUP = 5
N_DOBLE_PARED = 5
N_ESTABLE_RECUP = 5
TOL_LATERAL_RECUP = 0.012
TOL_ANGULAR_RECUP = math.radians(2.0)
COHERENCIA_RECUP = math.radians(5.0)
RECHAZO_RECUP = math.radians(10.0)
MAX_ERROR_LATERAL_RECUP = 0.14
MAX_ERROR_ANGULAR_RECUP = math.radians(15)
MIN_AVANCE_RECUP = 0.15   # Evitar éxito sin entrar al ramal
MAX_AVANCE_RECUP = 1.05
MAX_TIEMPO_RECUP = 70.0
MIN_FRENTE_RECUP = 0.45
MAX_TRAMO_SIN_PARED = 0.78
MIN_AVANCE_TRAS_PAREDES = 0.15
# Seguimiento del ramal y parada final: criterio de la L validada previamente.
MARGEN_FRONTAL_FINAL = 0.060
MARGEN_EMERGENCIA_FINAL = 0.015
N_MEDIANA_FRONTAL = 5
V_SEGUIMIENTO = 0.040
V_SEGUIMIENTO_CERCA = 0.015
MAX_TIEMPO_SEGUIMIENTO = 170.0
MAX_AVANCE_SEGUIMIENTO = 3.60
MAX_INVALIDOS_PARED = 1  # Una lectura perdida provoca parada de seguridad, no marcha ciega.



def criterio_parada_frontal(frente_actual, historial_frontal, ancho):
    """Criterio de la fase 2-L: emergencia inmediata, parada normal por mediana."""
    if (frente_actual is None or ancho is None or
            not math.isfinite(frente_actual) or not math.isfinite(ancho) or ancho <= 0):
        return False, 'Frente/ancho invalidos', None, None
    normal = ancho/2 - OFFSET_LIDAR_X + MARGEN_FRONTAL_FINAL
    emergencia = ancho/2 - OFFSET_LIDAR_X + MARGEN_EMERGENCIA_FINAL
    if frente_actual <= emergencia:
        return True, 'Umbral frontal de emergencia', normal, emergencia
    if len(historial_frontal) >= N_MEDIANA_FRONTAL and statistics.median(historial_frontal) <= normal:
        return True, 'Umbral frontal mediano alcanzado', normal, emergencia
    return False, 'Continuar', normal, emergencia


def velocidad_final(frente, normal):
    distancia = frente - normal
    if distancia < 0.10:
        return V_SEGUIMIENTO_CERCA
    if distancia < 0.20:
        return min(V_SEGUIMIENTO, 0.025)
    return V_SEGUIMIENTO


def yaw_odom(od):
    q = od.pose.pose.orientation
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def xy_odom(od):
    p = od.pose.pose.position
    return p.x, p.y


def distancia_minima_scan(scan):
    v = [float(r) for r in scan.ranges
         if math.isfinite(r) and scan.range_min <= r <= scan.range_max]
    return min(v) if v else None


def proyectar_desplazamiento(p0, p1, theta):
    dx, dy = p1[0]-p0[0], p1[1]-p0[1]
    return dx*math.cos(theta)+dy*math.sin(theta), -dx*math.sin(theta)+dy*math.cos(theta)


def estimar_objetivo(odom_xy, yaw, p_lidar):
    # El LiDAR está ~0.035 m DETRÁS del centro del robot.
    avance_robot = p_lidar + OFFSET_LIDAR_X
    return (odom_xy[0]+avance_robot*math.cos(yaw),
            odom_xy[1]+avance_robot*math.sin(yaw))


class AproximacionT(Node):
    def __init__(self, mover, hasta="centro", direccion="izquierda"):
        super().__init__('aproximacion_interseccion_t')
        self.mover = mover
        self.hasta = hasta
        self.direccion = direccion
        self.sentido = +1 if direccion == 'izquierda' else -1
        self.giro_inicio_yaw = None
        self.giro_inicio_xy = None
        self.giro_ultimo_scan = -1
        self.giro_racha = 0
        self.giro_inicio_t = None
        self.ultimo_progreso_giro = 0.0
        self.recup_pared_inicio_avance = None
        self.recup_inicio_xy = None
        self.recup_inicio_t = None
        self.recup_yaw_ref = None
        self.recup_yaws = deque(maxlen=N_CALIBRAR_RECUP)
        self.recup_ultimo_scan = -1
        self.recup_scan_estable = -1
        self.recup_racha_doble = 0
        self.recup_pares = deque(maxlen=N_DOBLE_PARED)
        self.recup_bilateral = False
        self.recup_estables = 0
        self.recup_alertas = 0
        self.recup_ancho = ANCHO_RAMA_NOMINAL
        self.recup_ultimo_modo = None
        self.recup_distancia = 0.0
        self.frentes_final = deque(maxlen=N_MEDIANA_FRONTAL)
        self.ultimo_scan_final = -1
        self.inicio_seguimiento = None
        self.xy_inicio_seguimiento = None
        self.yaw_inicio_seguimiento = None
        self.ultima_pose_final = None
        self.final_estables = 0
        self.publicador = self.create_publisher(TwistStamped, '/cmd_vel', 10) if mover else None
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_timer(0.05, self.control)
        self.scan = self.odom = None
        self.ts_scan = self.ts_odom = None
        self.scan_id = 0
        self.procesado = -1
        self.inicio = time.monotonic()
        self.ultima_impresion = 0
        self.estado = 'ESPERA'
        self.resultado = ''
        self.terminado = False
        self.reposo_desde = None
        self.lados = {l: EstadoLado() for l in ('izquierda', 'derecha')}
        self.racha_t = 0
        self.racha_centrado = 0
        self.racha_sin_pared = 0
        self.muestras_ancho = deque(maxlen=5)
        self.frente = None
        self.pared = None
        self.dL = None
        self.ey = self.etL = None
        self.t_est = None
        self.meta_xy = None
        self.origen_ref = None
        self.yaw_ref = None
        self.offset_lateral_inicio = None
        self.ultima_ey = None
        self.perdida_xy = None
        self.primera_odom_xy = None
        self.ultimo_odom_xy = None
        self.ultimo_comando = (0.0, 0.0)
        self.csv_path = Path(__file__).resolve().parent / 'resultados_intersecciones' / (
            'aproximacion_t_' + ('movimiento' if mover else 'diagnostico') + '_'
            + datetime.now().strftime('%Y%m%d_%H%M%S') + '.csv')
        self.csv_path.parent.mkdir(parents=True, exist_ok=True)
        self.fh = self.csv_path.open('w', newline='', encoding='utf-8')
        self.escritor = csv.writer(self.fh)
        self.escritor.writerow(['tiempo_s','estado','frente_m','dR_m','dL_m','ey_m',
                                'et_lidar_deg','p_lidar_m','restante_odom_m',
                                'desvio_odom_m','v_cmd','w_cmd','nota','recup_modo','recup_estables','recup_avance_m'])
        self.get_logger().info(
            f'ENSAYO T — {"MOVIMIENTO ACTIVADO" if mover else "DIAGNOSTICO PASIVO"}. '
            f'Meta={self.hasta}; direccion={self.direccion}. CSV={self.csv_path}')

    def on_odom(self, od):
        pos = xy_odom(od)
        yaw = yaw_odom(od)
        if not all(math.isfinite(q) for q in (*pos, yaw,
                        od.twist.twist.linear.x, od.twist.twist.angular.z)):
            self.fallo('Odometria no finita')
            return
        if self.ultimo_odom_xy is not None and self.mover and not self.terminado:
            if math.dist(pos, self.ultimo_odom_xy) > 0.10:
                self.fallo('Salto odometrico mayor de 10 cm: reiniciar la prueba')
                return
        self.ultimo_odom_xy = pos
        self.odom = od
        self.ts_odom = time.monotonic()

    def on_scan(self, scan):
        if not scan.ranges or not math.isfinite(scan.angle_increment) or scan.angle_increment <= 0:
            return
        self.scan = scan
        self.ts_scan = time.monotonic()
        self.scan_id += 1
        self.frente = lectura_frontal(scan)
        self.pared = recta_pared_derecha(scan)
        self.dL = distancia_pared_izquierda(scan)
        if self.pared is not None and self.dL is not None:
            dR, ang, _ = self.pared
            self.ey = (self.dL-dR)/2
            self.etL = ang
            ancho = self.dL+dR
            if ANCHO_ESPERADO_MIN <= ancho <= ANCHO_ESPERADO_MAX:
                self.muestras_ancho.append(ancho)
        else:
            self.ey = self.etL = None
        if self.estado in ('ESPERA','BUSCAR_T','APROXIMAR'):
            for nombre, e in self.lados.items():
                analizar_lado(scan, nombre, e, self.frente)
            self.t_est = estimar_t(self.lados['izquierda'], self.lados['derecha'], self.frente)
        # Solo barridos NUEVOS cuentan para confirmaciones temporales
        correcto = self.t_est is not None and self.t_est['compatible']
        if self.estado in ('BUSCAR_T', 'APROXIMAR'):
            self.racha_t = self.racha_t + 1 if correcto else 0
            centrado = (self.ey is not None and self.etL is not None
                         and abs(self.ey) <= TOL_CENTRADO_PREVIO
                         and abs(self.etL) <= TOL_RUMBO_PREVIO)
            self.racha_centrado = self.racha_centrado + 1 if centrado else 0

    def publicar(self, v=0.0, w=0.0):
        self.ultimo_comando = (v, w)
        if self.publicador is None:
            return
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        self.publicador.publish(m)

    def otros_publicadores(self):
        if not self.mover:
            return False
        try:
            return any(x.node_name != self.get_name()
                       for x in self.get_publishers_info_by_topic('/cmd_vel'))
        except Exception:
            return True

    def cambiar(self, nuevo, comentario=''):
        self.estado = nuevo
        self.get_logger().info('ESTADO → ' + nuevo + (' | '+comentario if comentario else ''))

    def fallo(self, motivo):
        if self.terminado:
            return
        self.publicar()
        self.terminado = True
        self.resultado = 'PARADA DE SEGURIDAD: ' + motivo
        self.get_logger().error(self.resultado)

    def fin(self, motivo):
        self.publicar()
        self.terminado = True
        self.resultado = 'ENSAYO TERMINADO: ' + motivo
        self.get_logger().info(self.resultado)

    def log(self, nota, restante=None, desvio=None):
        now = time.monotonic()
        self.escritor.writerow([f'{now-self.inicio:.3f}', self.estado,
              '' if self.frente is None else f'{self.frente:.4f}',
              '' if self.pared is None else f'{self.pared[0]:.4f}',
              '' if self.dL is None else f'{self.dL:.4f}',
              '' if self.ey is None else f'{self.ey:.5f}',
              '' if self.etL is None else f'{math.degrees(self.etL):.3f}',
              '' if self.t_est is None else f'{self.t_est["centro_t_lidar_m"]:.4f}',
              '' if restante is None else f'{restante:.4f}',
              '' if desvio is None else f'{desvio:.4f}',
              f'{self.ultimo_comando[0]:.4f}', f'{self.ultimo_comando[1]:.4f}', nota,
              self.recup_ultimo_modo or '', self.recup_estables, f'{self.recup_distancia:.4f}'])
        self.fh.flush()
        if now-self.ultima_impresion > 1.0:
            self.ultima_impresion = now
            self.get_logger().info(f'{self.estado}: {nota}; frente={self.frente}; '
                f'ey={self.ey}; et={math.degrees(self.etL) if self.etL is not None else None}; '
                f'restante={restante}; v={self.ultimo_comando[0]:.3f}, '
                f'w={self.ultimo_comando[1]:+.3f}')

    def control(self):
        if self.terminado:
            self.publicar()
            return
        now = time.monotonic()
        if now-self.inicio > MAX_EJECUCION:
            return self.fallo('Tiempo maximo de ensayo excedido')
        if self.scan is None or self.odom is None:
            self.publicar()
            if now-self.inicio > MAX_ARRANQUE:
                return self.fallo('No llegan /scan y /odom')
            return
        if now-self.ts_scan > MAX_EDAD or now-self.ts_odom > MAX_EDAD:
            return self.fallo('Datos LiDAR/odometria obsoletos')
        if self.otros_publicadores():
            return self.fallo('Otro publicador detectado en /cmd_vel')
        if self.frente is None or not math.isfinite(self.frente):
            return self.fallo('Lectura frontal no confiable')
        if self.frente <= MARGEN_FRONTAL_MIN:
            return self.fallo('Pared frontal demasiado cercana')
        dmin = distancia_minima_scan(self.scan)
        if dmin is None or dmin <= DISTANCIA_LIBRE_MIN:
            return self.fallo('Distancia LiDAR global de seguridad incumplida')

        if self.estado == 'ESPERA':
            self.publicar()
            t = self.odom.twist.twist
            if abs(t.linear.x) > 0.005 or abs(t.angular.z) > 0.02:
                return self.fallo('Robot no esta detenido al iniciar')
            if self.pared is not None and self.dL is not None and len(self.muestras_ancho) == 5:
                self.primera_odom_xy = xy_odom(self.odom)
                self.cambiar('BUSCAR_T', 'Ancho inicial confirmado')
            elif now-self.inicio > MAX_ARRANQUE:
                self.fallo('No hay dos paredes iniciales confiables')
            return

        if self.estado in ('BUSCAR_T','APROXIMAR'):
            if self.frente < 0.48 and self.meta_xy is None:
                return self.fallo('No se confirmó T antes de aproximarse a la pared frontal')
            if self.racha_t >= N_COINCIDENCIAS and self.meta_xy is None:
                if self.racha_centrado < CONFIRMACION_CENTRADO:
                    self.publicar()
                    self.log('Interseccion reconocida; centrado aun fuera de tolerancia')
                    return
                if self.etL is None or self.ey is None:
                    return self.fallo('No hay paredes para fijar referencia inicial')
                pos = xy_odom(self.odom)
                yaw = yaw_odom(self.odom)
                # Definir la dirección del pasillo a partir del ángulo relativo a la pared.
                theta_ref = wrap(yaw-self.etL)
                p_lidar = self.t_est['centro_t_lidar_m']
                if not (0.35 <= p_lidar+OFFSET_LIDAR_X <= 1.20):
                    return self.fallo('Centro estimado fuera de rango de aproximacion')
                self.meta_xy = estimar_objetivo(pos, yaw, p_lidar)
                self.origen_ref = pos
                self.yaw_ref = theta_ref
                self.offset_lateral_inicio = self.ey
                self.ultima_ey = self.ey
                self.cambiar('APROXIMAR', f'P_LiDAR={p_lidar:.3f}; avance≈{p_lidar+OFFSET_LIDAR_X:.3f} m')

            if self.meta_xy is None:
                if self.pared is None or self.dL is None or self.ey is None or self.etL is None:
                    return self.fallo('Se perdieron paredes antes de detectar la T')
                if abs(self.ey) > TOL_CENTRADO_MAX or abs(self.etL)>TOL_ANGULO_CONTROL:
                    return self.fallo('Error inicial de posicion/orientacion excesivo')
                _, w = velocidad_angular(self.ey, self.etL)
                v = V_PASILLO if self.frente > 1.0 else V_APROX
                self.publicar(v, max(-MAX_W, min(MAX_W, w)))
                self.log('Buscando confirmación geométrica de T')
                return

        if self.estado == 'APROXIMAR':
            pos = xy_odom(self.odom)
            yaw = yaw_odom(self.odom)
            # Distancia que falta sobre el eje de entrada congelado.
            restante, _ = proyectar_desplazamiento(pos, self.meta_xy, self.yaw_ref)
            _, lateral_transcurrido = proyectar_desplazamiento(self.origen_ref, pos, self.yaw_ref)
            # ey positivo significa robot a la derecha: corregir hacia izquierda.
            # Desplazamiento lateral positivo es a la izquierda. De ahí el signo negativo.
            ey_odom = self.offset_lateral_inicio - lateral_transcurrido
            desvio = abs(ey_odom)
            err_yaw = wrap(yaw-self.yaw_ref)
            if restante <= TOL_PARADA:
                self.publicar()
                self.cambiar('PARADA_CENTRO', f'restante={restante:.3f} m')
                self.reposo_desde = now
                self.log('Centro alcanzado (criterio odometrico)', restante, desvio)
                return
            if abs(err_yaw)>TOL_RUMBO_ODOM or desvio>TOL_DESVIO_ODOM:
                return self.fallo('Desviacion odometrica fuera de tolerancia')
            if self.frente < MARGEN_FRONTAL_MIN + 0.04:
                return self.fallo('Sin margen frontal para continuar hacia el centro')
            if self.pared is not None and self.dL is not None and self.ey is not None and self.etL is not None:
                self.racha_sin_pared = 0
                self.perdida_xy = None
                if abs(self.ey)>TOL_CENTRADO_MAX or abs(self.etL)>TOL_ANGULO_CONTROL:
                    return self.fallo('Seguimiento de paredes inseguro')
                self.ultima_ey = self.ey
                _, w = velocidad_angular(self.ey, self.etL)
                modo = 'dos_paredes'
            else:
                self.racha_sin_pared += 1 if self.scan_id != self.procesado else 0
                if self.perdida_xy is None:
                    self.perdida_xy = pos
                    if self.ultima_ey is None or abs(self.ultima_ey)>TOL_CENTRADO_PREVIO:
                        return self.fallo('Se perdieron paredes sin centrado previo')
                avance_sin_referencia = math.dist(pos, self.perdida_xy)
                if avance_sin_referencia > MAX_AVANCE_TRAS_PERDIDA:
                    return self.fallo('Limite de avance sin paredes excedido')
                # Mismo objetivo central y orientación de referencia, sin correcciones fuertes.
                _, w = velocidad_angular(ey_odom, err_yaw)
                modo = 'odom_referencia'
            self.procesado = self.scan_id
            v = V_APROX if restante>0.16 else V_CERCA
            if self.frente < 0.65:
                v=min(v,V_CERCA)
            self.publicar(v, max(-MAX_W, min(MAX_W, w)))
            self.log(modo, restante, desvio)
            return

        if self.estado == 'PARADA_CENTRO':
            self.publicar()
            if now-self.reposo_desde >= REPOSO_FINAL:
                pos = xy_odom(self.odom)
                resto, lateral = proyectar_desplazamiento(pos, self.meta_xy, self.yaw_ref)
                t = self.odom.twist.twist
                if abs(resto) > 0.045 or abs(lateral) > MAX_DESVIO_CENTRO_GIRO:
                    return self.fallo('La pose cambio demasiado durante el reposo')
                if abs(t.linear.x) > TOL_REPOSO_V or abs(t.angular.z) > TOL_REPOSO_W:
                    return self.fallo('No se confirmo reposo en el centro')
                if self.hasta == 'centro':
                    return self.fin(f'Parada ante interseccion T; error longitudinal={resto:.3f} m, '
                                    f'error lateral={lateral:.3f} m. SIN giro.')
                self.giro_racha = 0
                self.giro_ultimo_scan = self.scan_id
                self.cambiar('COMPROBAR_GIRO', f'Giro solicitado: {self.direccion}; v=0')
            return

        if self.estado == 'COMPROBAR_GIRO':
            self.publicar()
            pos = xy_odom(self.odom)
            yaw = yaw_odom(self.odom)
            t = self.odom.twist.twist
            resto, lateral = proyectar_desplazamiento(pos, self.meta_xy, self.yaw_ref)
            err_rumbo = abs(wrap(yaw - self.yaw_ref))
            # Si se gira en el centro de la T, la rotacion en el lugar tiene
            # espacio para ambos sentidos. No usar un mapa SDF en el control.
            if (abs(resto) > 0.045 or abs(lateral) > MAX_DESVIO_CENTRO_GIRO
                    or err_rumbo > math.radians(8)):
                return self.fallo('Pose del centro no apta para giro')
            if abs(t.linear.x) > TOL_REPOSO_V or abs(t.angular.z) > TOL_REPOSO_W:
                return self.fallo('Robot no permanece quieto antes del giro')
            if self.frente < MIN_FRONTAL_GIRO or dmin < MIN_LIBRE_GIRO:
                return self.fallo('Espacio libre insuficiente para autorizar giro')
            if self.scan_id != self.giro_ultimo_scan:
                self.giro_ultimo_scan = self.scan_id
                self.giro_racha += 1
            if self.giro_racha >= CONFIRMAR_GIRO_BARRIDOS:
                self.giro_inicio_yaw = yaw
                self.giro_inicio_xy = pos
                self.giro_inicio_t = now
                self.cambiar('GIRANDO', f'{self.direccion} 90 grados; avance=0')
            return

        if self.estado == 'GIRANDO':
            if now - self.giro_inicio_t > MAX_GIRO_TIEMPO:
                return self.fallo('Tiempo maximo de giro excedido')
            if dmin < MIN_LIBRE_GIRO:
                return self.fallo('Obstaculo demasiado cercano durante el giro')
            if math.dist(xy_odom(self.odom), self.giro_inicio_xy) > MAX_CAMBIO_POS_DURANTE_GIRO:
                return self.fallo('Traslacion inesperada durante giro in situ')
            yaw = yaw_odom(self.odom)
            progreso = wrap(yaw - self.giro_inicio_yaw)
            progreso_dirigido = self.sentido * progreso
            if progreso_dirigido < math.radians(-3) or progreso_dirigido > math.radians(105):
                return self.fallo('Sentido de giro incorrecto o giro excesivo')
            omega, completado = velocidad_de_giro_relativo(progreso, self.sentido)
            self.ultimo_progreso_giro = progreso_dirigido
            if completado:
                self.publicar()
                self.reposo_desde = now
                self.cambiar('PARADA_POST_GIRO',
                             f'Giro odometrico={math.degrees(progreso_dirigido):.3f} grados')
                return
            self.publicar(0.0, omega)
            self.log('giro_' + self.direccion)
            return

        if self.estado == 'PARADA_POST_GIRO':
            self.publicar()
            if now - self.reposo_desde < REPOSO_FINAL:
                return
            t = self.odom.twist.twist
            if abs(t.linear.x) > TOL_REPOSO_V or abs(t.angular.z) > TOL_REPOSO_W:
                return self.fallo('Robot no quedo quieto tras girar')
            yaw = yaw_odom(self.odom)
            progreso = self.sentido * wrap(yaw - self.giro_inicio_yaw)
            if abs(math.degrees(progreso) - 90) > 5:
                return self.fallo('Error angular post-giro mayor que 5 grados')
            if self.hasta == 'giro':
                return self.fin(f'Giro {self.direccion} completado; '
                                f'angulo odometrico={math.degrees(progreso):.3f} grados. '
                                'SIN avance posterior.')
            # Reutilizar la referencia angular del giro validado. La calibración
            # con pared confirmará posteriormente su compatibilidad.
            self.recup_inicio_xy = xy_odom(self.odom)
            self.recup_inicio_t = now
            self.recup_yaws.clear()
            self.recup_ultimo_scan = self.scan_id
            self.recup_scan_estable = self.scan_id
            self.recup_racha_doble = 0
            self.recup_pares.clear()
            self.recup_bilateral = False
            self.recup_estables = 0
            self.recup_alertas = 0
            self.recup_distancia = 0.0
            self.recup_yaw_ref = yaw_odom(self.odom)
            self.cambiar('ENTRAR_RAMAL', 'Avance odometrico limitado hasta recuperar las paredes')
            return

        if self.estado == 'ENTRAR_RAMAL':
            pos = xy_odom(self.odom)
            avance, lateral = proyectar_desplazamiento(self.recup_inicio_xy, pos, self.recup_yaw_ref)
            self.recup_distancia = avance
            if now-self.recup_inicio_t > MAX_TIEMPO_RECUP:
                return self.fallo('Tiempo excedido al entrar al ramal')
            if avance < -0.025 or avance > MAX_TRAMO_SIN_PARED:
                return self.fallo('No reaparecieron paredes antes del limite odometrico')
            if abs(lateral) > TOL_DESVIO_ODOM:
                return self.fallo('Desviacion lateral excesiva sin referencias')
            if self.frente <= MIN_FRENTE_RECUP:
                return self.fallo('Pared frontal cercana durante entrada al ramal')
            error = wrap(yaw_odom(self.odom)-self.recup_yaw_ref)
            if abs(error)>TOL_RUMBO_ODOM:
                return self.fallo('Error angular excesivo durante entrada sin paredes')
            if self.scan_id != self.recup_ultimo_scan:
                self.recup_ultimo_scan = self.scan_id
                dR = recta_pared_derecha(self.scan)
                dL = recta_pared_izquierda(self.scan)
                if paredes_compatibles(dR, dL, self.recup_ancho):
                    self.recup_yaws.append(wrap(yaw_odom(self.odom)-dR[1]))
                else:
                    self.recup_yaws.clear()
            if len(self.recup_yaws)>=N_CALIBRAR_RECUP:
                referencia_lidar = math.atan2(
                    statistics.mean(math.sin(a) for a in self.recup_yaws),
                    statistics.mean(math.cos(a) for a in self.recup_yaws))
                if abs(wrap(referencia_lidar-self.recup_yaw_ref))>math.radians(8):
                    return self.fallo('Nueva referencia de paredes discrepa del rumbo de entrada')
                self.recup_yaw_ref = referencia_lidar
                self.recup_pared_inicio_avance = avance
                self.recup_ultimo_scan = self.scan_id
                self.recup_scan_estable = self.scan_id
                self.recup_estables = 0
                self.cambiar('RECUPERACION',
                             f'Paredes nuevas detectadas tras avance={avance:.3f} m')
                self.publicar()
                return
            # Solo se usa odometría en este tramo corto. No corregir usando
            # rectas de paredes que aún pertenecen al pasillo anterior.
            w = max(-0.10,min(0.10,-1.5*error-0.9*lateral))
            self.publicar(V_RECUP_PRECAUCION,w)
            self.recup_ultimo_modo = 'odom_entrada'
            self.log('Entrada al ramal sin paredes', avance, abs(lateral))
            return

        if self.estado == 'RECUPERACION':
            pos = xy_odom(self.odom)
            avance, lateral = proyectar_desplazamiento(self.recup_inicio_xy, pos, self.recup_yaw_ref)
            self.recup_distancia = avance
            if now-self.recup_inicio_t > MAX_TIEMPO_RECUP:
                return self.fallo('Tiempo maximo de recuperacion excedido')
            if avance < -0.025 or avance > MAX_AVANCE_RECUP:
                return self.fallo('Limite de desplazamiento de recuperacion excedido')
            if abs(lateral) > TOL_DESVIO_ODOM:
                return self.fallo('Desviacion lateral odometrica excesiva en recuperacion')
            if self.frente is None or self.frente <= MIN_FRENTE_RECUP:
                return self.fallo('Pared frontal demasiado cercana en ramal')
            err_odom = wrap(yaw_odom(self.odom) - self.recup_yaw_ref)
            if abs(err_odom)>TOL_RUMBO_ODOM:
                return self.fallo('Orientacion odometrica fuera de tolerancia en recuperacion')
            dR = recta_pared_derecha(self.scan)
            dL = recta_pared_izquierda(self.scan)
            compatible = paredes_compatibles(dR, dL, self.recup_ancho)
            if self.scan_id != self.recup_ultimo_scan:
                self.recup_ultimo_scan = self.scan_id
                if compatible:
                    self.recup_racha_doble += 1
                    self.recup_pares.append((dL[0],dR[0]))
                    if self.recup_racha_doble >= N_DOBLE_PARED:
                        self.recup_bilateral = True
                else:
                    self.recup_racha_doble = 0
                    self.recup_bilateral = False
                    self.recup_pares.clear()
            if dR is None:
                return self.fallo('Pared derecha del nuevo ramal no confiable')
            if self.recup_bilateral and compatible and len(self.recup_pares)==N_DOBLE_PARED:
                med_dL = statistics.median(x[0] for x in self.recup_pares)
                med_dR = statistics.median(x[1] for x in self.recup_pares)
                ey = (med_dL-med_dR)/2
                modo = 'dos_paredes_nuevo'
            else:
                ey = self.recup_ancho/2-dR[0]
                modo = 'derecha_nuevo'
            etL = dR[1]
            if abs(ey)>MAX_ERROR_LATERAL_RECUP or abs(etL)>MAX_ERROR_ANGULAR_RECUP:
                return self.fallo('Error de pared fuera de limite en recuperacion')
            diferencia = abs(wrap(etL-err_odom))
            if diferencia > RECHAZO_RECUP:
                return self.fallo('Rechazo angular: LiDAR y odometria difieren mas de 10 grados')
            self.recup_ultimo_modo = modo
            # Controlar rachas por identificador; usar variable separada de la
            # medición lateral para no contar el mismo barrido varias veces.
            if self.scan_id != getattr(self, 'recup_scan_estable', -1):
                self.recup_scan_estable = self.scan_id
                estable = abs(ey)<=TOL_LATERAL_RECUP and abs(etL)<=TOL_ANGULAR_RECUP and diferencia<=COHERENCIA_RECUP
                self.recup_estables = self.recup_estables+1 if estable else 0
                self.recup_alertas = self.recup_alertas+1 if diferencia>COHERENCIA_RECUP else 0
            if self.recup_alertas>=3:
                return self.fallo('Incoherencia angular persistente en recuperación')
            if (self.recup_pared_inicio_avance is not None and
                    avance-self.recup_pared_inicio_avance >= MIN_AVANCE_TRAS_PAREDES and
                    self.recup_estables>=N_ESTABLE_RECUP):
                self.publicar()
                if self.hasta == 'final':
                    self.frentes_final.clear()
                    self.ultimo_scan_final = self.scan_id
                    self.inicio_seguimiento = now
                    self.xy_inicio_seguimiento = xy_odom(self.odom)
                    self.yaw_inicio_seguimiento = yaw_odom(self.odom)
                    self.final_estables = self.recup_estables
                    self.cambiar('SEGUIR_RAMAL',
                                 f'Centrado confirmado; avance previo={avance:.3f} m; filtro frontal reiniciado')
                else:
                    self.reposo_desde = now
                    self.cambiar('PARADA_RECUPERACION', f'Avance={avance:.3f} m; 5 barridos estables')
                return
            _, w = velocidad_angular(ey, etL)
            v = V_RECUP if diferencia<=COHERENCIA_RECUP else V_RECUP_PRECAUCION
            self.publicar(v, max(-MAX_W_RECUP,min(MAX_W_RECUP,w)))
            self.log(modo+f'; estables={self.recup_estables}/5; avance={avance:.3f}', avance, abs(lateral))
            return

        if self.estado == 'SEGUIR_RAMAL':
            # El historial comienza DESPUES de confirmar la recuperacion.
            if self.scan_id != self.ultimo_scan_final:
                self.ultimo_scan_final = self.scan_id
                self.frentes_final.append(self.frente)
            avance_final, desvio_final = proyectar_desplazamiento(
                self.xy_inicio_seguimiento, xy_odom(self.odom), self.yaw_inicio_seguimiento)
            if now - self.inicio_seguimiento > MAX_TIEMPO_SEGUIMIENTO:
                return self.fallo('Tiempo maximo de seguimiento del ramal excedido')
            if avance_final < -0.025 or avance_final > MAX_AVANCE_SEGUIMIENTO:
                return self.fallo('Distancia maxima de seguimiento del ramal excedida')
            if abs(desvio_final) > 0.15:
                return self.fallo('Desviacion acumulada excesiva durante el seguimiento')
            if self.frente is None:
                return self.fallo('Medicion frontal invalida en seguimiento')
            parar, motivo, umbral, emergencia = criterio_parada_frontal(
                self.frente, self.frentes_final, self.recup_ancho)
            if umbral is None:
                return self.fallo('No se pudo definir umbral frontal seguro')
            if parar:
                self.publicar()
                self.reposo_desde = now
                self.cambiar('PARADA_FINAL_T',
                             f'{motivo}; frente={self.frente:.3f} m; '
                             f'umbral={umbral:.3f} m; emergencia={emergencia:.3f} m')
                return
            # Igual que en RECUPERACION: pared derecha, bilateral al estar confirmada,
            # cotejo angular con odometria y limites que detienen ante datos invalidos.
            dR = recta_pared_derecha(self.scan)
            dL = recta_pared_izquierda(self.scan)
            if dR is None:
                return self.fallo('Pared derecha no confiable durante seguimiento final')
            compatible = paredes_compatibles(dR, dL, self.recup_ancho)
            if self.scan_id != self.recup_ultimo_scan:
                self.recup_ultimo_scan = self.scan_id
                if compatible:
                    self.recup_racha_doble += 1
                    self.recup_pares.append((dL[0], dR[0]))
                    if self.recup_racha_doble >= N_DOBLE_PARED:
                        self.recup_bilateral = True
                else:
                    self.recup_racha_doble = 0
                    self.recup_bilateral = False
                    self.recup_pares.clear()
            if self.recup_bilateral and compatible and len(self.recup_pares) == N_DOBLE_PARED:
                dLm = statistics.median(x[0] for x in self.recup_pares)
                dRm = statistics.median(x[1] for x in self.recup_pares)
                ey = (dLm - dRm)/2
                modo = 'dos_paredes_final'
            else:
                ey = self.recup_ancho/2 - dR[0]
                modo = 'derecha_final'
            etL = dR[1]
            err_odom = wrap(yaw_odom(self.odom)-self.recup_yaw_ref)
            if (abs(ey) > MAX_ERROR_LATERAL_RECUP or
                    abs(etL) > MAX_ERROR_ANGULAR_RECUP or
                    abs(err_odom) > TOL_RUMBO_ODOM):
                return self.fallo('Error lateral/angular excesivo durante seguimiento final')
            diferencia = abs(wrap(etL - err_odom))
            if diferencia > RECHAZO_RECUP:
                return self.fallo('LiDAR y odometria discrepan mas de 10 grados en seguimiento')
            if self.scan_id != self.recup_scan_estable:
                self.recup_scan_estable = self.scan_id
                self.recup_alertas = self.recup_alertas+1 if diferencia > COHERENCIA_RECUP else 0
            if self.recup_alertas >= 3:
                return self.fallo('Incoherencia angular persistente durante seguimiento')
            _, w = velocidad_angular(ey, etL)
            v = velocidad_final(self.frente, umbral)
            if diferencia > COHERENCIA_RECUP:
                v = min(v, V_RECUP_PRECAUCION)
            self.recup_ultimo_modo = modo
            self.publicar(v, max(-MAX_W_RECUP, min(MAX_W_RECUP, w)))
            self.log(f'{modo}; avance_final={avance_final:.3f}; umbral={umbral:.3f}',
                     self.frente-umbral, abs(desvio_final))
            return

        if self.estado == 'PARADA_FINAL_T':
            self.publicar()
            if now-self.reposo_desde < REPOSO_FINAL:
                return
            t = self.odom.twist.twist
            if abs(t.linear.x) > TOL_REPOSO_V or abs(t.angular.z) > TOL_REPOSO_W:
                return self.fallo('Robot no quedo quieto ante la pared final')
            return self.fin(f'Recorrido T por la {self.direccion} completado; '
                            f'frente final={self.frente:.3f} m; '
                            f'umbral normal={self.recup_ancho/2-OFFSET_LIDAR_X+MARGEN_FRONTAL_FINAL:.3f} m. '
                            'Robot detenido.')

        if self.estado == 'PARADA_RECUPERACION':
            self.publicar()
            if now-self.reposo_desde < REPOSO_FINAL:
                return
            t = self.odom.twist.twist
            if abs(t.linear.x)>TOL_REPOSO_V or abs(t.angular.z)>TOL_REPOSO_W:
                return self.fallo('Robot no quedo quieto tras recuperacion')
            return self.fin(f'Recuperacion {self.direccion} confirmada: '
                            f'{self.recup_estables} barridos estables, avance={self.recup_distancia:.3f} m. '
                            'SIN avance hasta pared final.')

        # Estado final inesperado.
        return self.fallo('Estado no reconocido: ' + str(self.estado))

    def cerrar(self):
        self.publicar()
        if not self.fh.closed:
            self.fh.close()


def main():
    parser = argparse.ArgumentParser(description='Ensayo de T con aproximacion, giro, recuperacion y parada final')
    modos = parser.add_mutually_exclusive_group()
    modos.add_argument('--diagnostico', action='store_true', help='Solo observa, no mueve (defecto)')
    modos.add_argument('--mover', action='store_true', help='Publica TwistStamped a /cmd_vel')
    parser.add_argument('--hasta', choices=('centro','giro','recuperacion','final'), default='centro',
                        help='Meta de esta ejecucion (por defecto centro)')
    parser.add_argument('--direccion', choices=('izquierda','derecha'), default='izquierda',
                        help='Ramal elegido para girar y recuperar centrado')
    args = parser.parse_args()
    rclpy.init()
    nodo = AproximacionT(args.mover, args.hasta, args.direccion)
    try:
        while rclpy.ok() and not nodo.terminado:
            rclpy.spin_once(nodo, timeout_sec=0.1)
    except KeyboardInterrupt:
        nodo.get_logger().warn('Interrumpido; ordenando parada')
    finally:
        nodo.cerrar()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
