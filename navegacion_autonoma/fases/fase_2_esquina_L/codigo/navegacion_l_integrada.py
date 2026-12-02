#!/usr/bin/env python3
"""Integración incremental de navegación por la esquina L: ROS 2 Jazzy.

Un solo nodo, un solo publicador TwistStamped a /cmd_vel. SOLO el escenario
estático `esquina_l.sdf`: dos corredores de 0.80 m, izquierda +90°.

Modos:
  --diagnostico (defecto): no crea publicador ni permite movimiento.
  --mover --hasta aproximacion: se detiene ANTES del giro (primera prueba).
  --mover --hasta giro: ejecuta el giro y se detiene.
  --mover --hasta recuperacion: se detiene después de la recuperación.
  --mover --hasta final: completa la L y se detiene ante pared final.

IMPORTANTE: cada prueba INTEGRADA comienza desde una instancia nueva del
mundo con el robot aproximadamente en (0,0,0). NO se permite teletransportar
el modelo una vez iniciada la máquina de estados. No hay uso de Gazebo ground
truth: la localización nominal se ancla con LiDAR y se propaga con odometría.
La diferencia odometría/Gazebo medida durante el giro NO se ha resuelto;
esta implementación incorpora márgenes, validación con LiDAR y paradas, pero
NO garantiza ausencia de colisiones ni sustituye un planificador general.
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

from geometria_l import (
    ANCHO, DISTANCIA_SEGURA, X_FRENTE, X_CENTRO_NUEVO,
    OFFSET_LIDAR_X, distancia_minima_mapa, distancia_minima_puntos_lidar,
    estimacion_inicio, pertenece_a_pasillos, transformar_desplazamiento,
    velocidad_angular, velocidad_de_giro_relativo, wrap,
)
from soporte_integracion.detector_aperturas_v2 import (
    EstadoLado, analizar_lado, lectura_frontal, mediana,
)
from soporte_integracion.recuperacion_pasillo_l_v2 import (
    recta_pared_derecha, recta_pared_izquierda,
    paredes_compatibles, distancia_pared_izquierda,
)

# Ganancias y velocidades previamente ensayadas.
V_PASILLO = 0.050
V_APROX = 0.025
V_RECUP = 0.025
V_DISCREPANCIA = 0.0125
OMEGA_MAX = 0.30
COHERENCIA = math.radians(5)
RECHAZO = math.radians(10)
TOL_LATERAL = 0.012
TOL_ANGULO = math.radians(2)
UMBRAL_PARADA_CENTRO = 0.060  # antes del centro del nuevo corredor
MARGEN_FRONTAL_FINAL = 0.060  # margen de parada normal, fase 1
MARGEN_EMERGENCIA_FINAL = 0.015  # umbral de emergencia, fase 1
N_MEDIANA_FRONTAL = 5  # mediana temporal de cinco barridos, fase 1
MAX_EDAD = 0.75
MAX_INICIO = 12.0
MAX_TOTAL = 240.0
MAX_RECUP = 1.30  # avance desde el giro hasta confirmar, en este mundo
MAX_RECUP_TIEMPO = 90.0
MAX_GIRO_TIEMPO = 15.0
PERIODO = 0.05
N_CALIBRACION = 5
BARRIDOS_DOBLE = 5
BARRIDOS_ESTABLES = 5
BARRIDOS_GIRO_SEGURO = 5
REPOSO_MINIMO = 0.80
DIAGNOSTICO_SEGUNDOS = 10.0


def yaw_odom(msg):
    q = msg.pose.pose.orientation
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def odom_quieto(msg):
    t = msg.twist.twist
    return abs(t.linear.x) < 0.005 and abs(t.angular.z) < 0.02


def fmt(v, decimals=3):
    return '—' if v is None else f'{v:.{decimals}f}'


def criterio_parada_frontal(frente_actual, historial_frontal, ancho):
    """Criterio frontal de fase 1 para el segundo pasillo.

    `frente_actual` es la mediana espacial de los rayos frontales (+/-3 grados)
    y `historial_frontal` contiene hasta cinco barridos independientes.
    Devuelve (debe_parar, motivo, umbral_normal, umbral_emergencia).
    """
    if (frente_actual is None or ancho is None or
            not math.isfinite(frente_actual) or
            not math.isfinite(ancho) or ancho <= 0):
        return False, 'Lectura frontal/ancho inválidos', None, None

    umbral_normal = ancho / 2 - OFFSET_LIDAR_X + MARGEN_FRONTAL_FINAL
    umbral_emergencia = ancho / 2 - OFFSET_LIDAR_X + MARGEN_EMERGENCIA_FINAL

    if frente_actual <= umbral_emergencia:
        return True, 'Umbral frontal de emergencia', umbral_normal, umbral_emergencia

    if len(historial_frontal) >= N_MEDIANA_FRONTAL:
        frontal_filtrado = statistics.median(historial_frontal)
        if frontal_filtrado <= umbral_normal:
            return True, 'Umbral frontal mediano alcanzado', umbral_normal, umbral_emergencia

    return False, 'Continuar', umbral_normal, umbral_emergencia


class NavegacionL(Node):
    def __init__(self, mover=False, hasta='aproximacion'):
        super().__init__('navegacion_l_integrada')
        self.mover = mover
        self.hasta = hasta
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10) if mover else None
        self.create_subscription(LaserScan, '/scan', self.recibir_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.recibir_odom, 10)
        self.scan = None
        self.odom = None
        self.ts = None
        self.to = None
        self.scan_id = 0
        self.scan_evaluado = -1
        self.creado = time.monotonic()
        self.estado_desde = self.creado
        self.ultimo_log = 0.0
        self.ultimo_comando = (0.,0.)
        self.ultimo_plan = (0.,0.)
        self.estado = 'CALIBRACION'
        self.resultado = ''
        self.finalizado = False
        self.alertas = 0
        self.estables = 0
        self.muestras_cal = []
        self.muestras_post = []
        self.mundo_0 = None
        self.odom_0 = None
        self.giro_mapa = None
        self.referencia_odom = None
        self.referencia_recup = None
        self.estados_apertura = {'izquierda': EstadoLado(), 'derecha': EstadoLado()}
        self.M_inicial = None
        self.M_nuevo = None
        self.etapa_angular = '—'
        self.derechas = deque(maxlen=5)
        self.frentes = deque(maxlen=5)
        self.pares_bilaterales = deque(maxlen=5)
        self.racha_bilateral = 0
        self.dos_paredes = False
        self.recta_derecha = None
        self.recta_izquierda = None
        self.min_lidar = None
        self.frente = None
        self.primera_orden_movimiento = None
        self.ultima_pose_odom = None
        self.ultimo_odom_recepcion = None
        self.orden_parada_desde = None
        self.giro_yaw_inicio = None
        self.giro_odo_xy_inicio = None
        self.comprobar_giro_racha = 0
        self.ref_recup_xy_inicio = None
        self.ref_recup_t_inicio = None
        self.diagnostico_desde = None
        self.ultimo_modo_lateral = '—'
        self.recuperacion_confirmada = False

        carpeta = Path(__file__).resolve().parent / 'resultados_fase2'
        carpeta.mkdir(exist_ok=True)
        tipo = 'movimiento' if mover else 'diagnostico'
        self.ruta_csv = carpeta / ('integracion_L_' + tipo + '_' +
                                   datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.csv')
        self.archivo = self.ruta_csv.open('w', newline='', encoding='utf-8')
        self.campos = ('t_s estado scan_id x_mundo_est y_mundo_est yaw_odom_deg '
                       'frente_m min_lidar_centro_m min_mapa_m dR_m dL_m '
                       'modo_lateral ey_m et_lidar_deg et_odom_deg dif_deg '
                       'M_nuevo_m racha_doble estables v_plan w_plan v_cmd w_cmd motivo').split()
        self.escritor = csv.DictWriter(self.archivo, fieldnames=self.campos)
        self.escritor.writeheader()
        self.get_logger().info(
            f'INTEGRACIÓN L — {"MOVIMIENTO" if mover else "DIAGNÓSTICO PASIVO"}; '
            f'hasta={hasta}; mapa=SDF esquina_l.sdf; registro={self.ruta_csv}')

    def recibir_scan(self, scan):
        self.scan = scan
        self.ts = time.monotonic()
        self.scan_id += 1
        self.frente = lectura_frontal(scan)
        self.min_lidar = distancia_minima_puntos_lidar(scan)
        self.recta_derecha = recta_pared_derecha(scan)
        self.recta_izquierda = recta_pared_izquierda(scan)
        if self.recta_derecha is not None:
            self.derechas.append(self.recta_derecha)
        if self.frente is not None:
            self.frentes.append(self.frente)
        if self.estado in ('CALIBRACION', 'PASILLO', 'APROXIMACION'):
            for lado, e in self.estados_apertura.items():
                analizar_lado(scan, lado, e, self.frente)
        if self.estado in ('CALIBRAR_RECUPERACION', 'RECUPERACION', 'CONTINUACION'):
            compatible = (self.M_nuevo is not None and
                          paredes_compatibles(self.recta_derecha, self.recta_izquierda,
                                               self.M_nuevo))
            if compatible:
                self.racha_bilateral += 1
                self.pares_bilaterales.append((self.recta_izquierda[0], self.recta_derecha[0]))
                if not self.dos_paredes and self.racha_bilateral >= BARRIDOS_DOBLE:
                    self.dos_paredes = True
                    self.get_logger().info('DOS PAREDES CONFIRMADAS: estimación bilateral activada')
            else:
                if self.dos_paredes:
                    self.get_logger().warn('Pared izquierda dejó de ser confiable; respaldo derecho')
                self.dos_paredes = False
                self.racha_bilateral = 0
                self.pares_bilaterales.clear()

    def recibir_odom(self, odom):
        p = odom.pose.pose.position
        q = odom.pose.pose.orientation
        if not all(math.isfinite(x) for x in
                   (p.x, p.y, q.x, q.y, q.z, q.w,
                    odom.twist.twist.linear.x, odom.twist.twist.angular.z)):
            self.fallo('Odometría no finita')
            return
        self.odom = odom
        self.to = time.monotonic()
        if self.ultima_pose_odom is not None and self.mover and self.estado not in ('FIN','FALLO'):
            salto = math.hypot(p.x-self.ultima_pose_odom[0], p.y-self.ultima_pose_odom[1])
            if salto > 0.10:
                self.fallo('Salto de odometría >10 cm (posible teleportación/reinicio)')
        self.ultima_pose_odom = (p.x, p.y)

    def publicar(self, v=0., w=0.):
        self.ultimo_comando = (float(v), float(w)) if self.pub is not None else (0., 0.)
        if self.pub is None:
            return
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(w)
        self.pub.publish(msg)

    def otros_publicadores(self):
        if not self.mover:
            return False
        try:
            return any(e.node_name != self.get_name()
                       for e in self.get_publishers_info_by_topic('/cmd_vel'))
        except Exception:
            return True  # fail closed

    def cambiar(self, estado, detalle=''):
        self.estado = estado
        self.estado_desde = time.monotonic()
        self.get_logger().info(f'ESTADO → {estado}' + (f' | {detalle}' if detalle else ''))

    def finalizar(self, mensaje):
        self.publicar(0,0)
        self.finalizado = True
        self.estado = 'FIN'
        self.resultado = mensaje
        self.get_logger().info(f'FIN: {mensaje}')

    def fallo(self, mensaje):
        if self.finalizado:
            return
        self.publicar(0,0)
        self.finalizado = True
        self.estado = 'FALLO'
        self.resultado = mensaje
        self.get_logger().error(f'PARADA DE SEGURIDAD: {mensaje}')

    def ubicacion_mundo(self):
        if self.mundo_0 is None or self.odom is None:
            return None
        p = self.odom.pose.pose.position
        return transformar_desplazamiento(self.mundo_0, self.odom_0,
                                          self.giro_mapa, (p.x,p.y))

    def angulo_lidar_derecha(self):
        if self.recta_derecha is None or not self.derechas:
            return None
        # La pared actual tiene que ser válida; no se usa solo un dato histórico.
        return statistics.median(p[1] for p in self.derechas)

    def distancia_derecha(self):
        if self.recta_derecha is None or not self.derechas:
            return None
        return statistics.median(p[0] for p in self.derechas)

    def error_lateral(self, fase, dR):
        if fase == 'PASILLO':
            dL = distancia_pared_izquierda(self.scan)
            if dL is None:
                return None, 'sin_pared_izquierda'
            return (dL-dR)/2, 'dos_paredes_inicial'
        if fase == 'APROXIMACION':
            return self.M_inicial/2-dR, 'derecha_original'
        if self.dos_paredes and len(self.pares_bilaterales)==BARRIDOS_DOBLE:
            dL = statistics.median(v[0] for v in self.pares_bilaterales)
            derecha = statistics.median(v[1] for v in self.pares_bilaterales)
            return (dL-derecha)/2, 'dos_paredes_nuevo'
        return self.M_nuevo/2-dR, 'derecha_nuevo'

    def registrar(self, ey=None, etL=None, etO=None, dif=None, modo='—', v=0., w=0., motivo=''):
        ahora = time.monotonic()
        ubicacion = self.ubicacion_mundo()
        dmin_map = distancia_minima_mapa(ubicacion) if ubicacion is not None else None
        linea = dict(t_s=f'{ahora-self.creado:.3f}', estado=self.estado, scan_id=self.scan_id,
                     x_mundo_est=fmt(ubicacion[0]) if ubicacion else '',
                     y_mundo_est=fmt(ubicacion[1]) if ubicacion else '',
                     yaw_odom_deg=fmt(math.degrees(yaw_odom(self.odom)), 3) if self.odom else '',
                     frente_m=fmt(self.frente), min_lidar_centro_m=fmt(self.min_lidar),
                     min_mapa_m=fmt(dmin_map), dR_m=fmt(self.distancia_derecha()),
                     dL_m=fmt(self.recta_izquierda[0]) if self.recta_izquierda else '',
                     modo_lateral=modo, ey_m=fmt(ey,5),
                     et_lidar_deg=fmt(math.degrees(etL),3) if etL is not None else '',
                     et_odom_deg=fmt(math.degrees(etO),3) if etO is not None else '',
                     dif_deg=fmt(math.degrees(dif),3) if dif is not None else '',
                     M_nuevo_m=fmt(self.M_nuevo), racha_doble=self.racha_bilateral,
                     estables=self.estables, v_plan=fmt(v,4), w_plan=fmt(w,5),
                     v_cmd=fmt(self.ultimo_comando[0],4), w_cmd=fmt(self.ultimo_comando[1],5),
                     motivo=motivo)
        self.escritor.writerow(linea)
        self.archivo.flush()
        if ahora-self.ultimo_log>1.0:
            self.ultimo_log = ahora
            self.get_logger().info(
                f'{self.estado}: modo={modo}, x_mundo≈{linea["x_mundo_est"]}, '
                f'y_mundo≈{linea["y_mundo_est"]}, frente={linea["frente_m"]} m, '
                f'dR={linea["dR_m"]} m, ey={linea["ey_m"]} m, '
                f'etL={linea["et_lidar_deg"]}°, dif={linea["dif_deg"]}°, '
                f'M={linea["M_nuevo_m"]} m, estables={self.estables}/5, '
                f'v_{"cmd" if self.mover else "plan"}={v:.3f}, '
                f'w_{"cmd" if self.mover else "plan"}={w:+.3f}')

    def comprobar_distancias(self):
        if self.min_lidar is None or self.min_lidar <= DISTANCIA_SEGURA:
            self.fallo('LiDAR: no hay distancia válida o separación <0.25 m')
            return False
        ubicacion = self.ubicacion_mundo()
        if ubicacion is not None:
            if not pertenece_a_pasillos(ubicacion):
                self.fallo('Localización estimada fuera de corredor libre nominal')
                return False
            d_map = distancia_minima_mapa(ubicacion)
            if d_map <= DISTANCIA_SEGURA:
                self.fallo(f'Segmentos SDF: separación nominal {d_map:.3f} m <0.25 m')
                return False
        return True

    def control(self):
        if self.finalizado:
            return
        ahora = time.monotonic()
        if ahora-self.creado>MAX_TOTAL:
            self.fallo('Límite temporal global excedido')
            return
        if self.scan is None or self.odom is None:
            self.publicar(0,0)
            if ahora-self.creado>MAX_INICIO:
                self.fallo('No llegan /scan y /odom')
            return
        if ahora-self.ts>MAX_EDAD or ahora-self.to>MAX_EDAD:
            self.fallo('Lecturas /scan o /odom obsoletas')
            return
        if self.otros_publicadores():
            self.fallo('Otro nodo publica en /cmd_vel')
            return
        if not self.comprobar_distancias():
            return

        nuevo_scan = self.scan_id != self.scan_evaluado
        if nuevo_scan:
            self.scan_evaluado = self.scan_id
        estado = self.estado
        yaw = yaw_odom(self.odom)
        quieto = odom_quieto(self.odom)
        linea = self.recta_derecha
        dR = self.distancia_derecha()
        etL = self.angulo_lidar_derecha()
        frente = self.frente
        ubicacion = self.ubicacion_mundo()

        if estado == 'CALIBRACION':
            self.publicar(0,0)
            if not quieto:
                self.fallo('Iniciar con robot completamente detenido')
                return
            if linea is not None and dR is not None and frente is not None and nuevo_scan:
                dL = distancia_pared_izquierda(self.scan)
                if dL is not None and 0.70 <= dL+dR <= 0.90 and abs(etL)<math.radians(8):
                    lugar = estimacion_inicio(frente, dR, etL)
                    self.muestras_cal.append((yaw, etL, lugar[0], lugar[1], dL+dR,
                                              self.odom.pose.pose.position.x,
                                              self.odom.pose.pose.position.y))
            if len(self.muestras_cal) >= N_CALIBRACION:
                x_est = statistics.median(q[2] for q in self.muestras_cal)
                y_est = statistics.median(q[3] for q in self.muestras_cal)
                if not (-0.18 < x_est < 0.18 and abs(y_est)<0.10):
                    self.fallo(f'Inicio fuera de origen: x≈{x_est:.3f}, y≈{y_est:.3f}; reiniciar Gazebo')
                    return
                self.mundo_0 = (x_est, y_est)
                self.odom_0 = (statistics.median(q[5] for q in self.muestras_cal),
                               statistics.median(q[6] for q in self.muestras_cal))
                self.giro_mapa = wrap(statistics.median(q[1]-q[0] for q in self.muestras_cal))
                self.referencia_odom = wrap(statistics.median(q[0]-q[1] for q in self.muestras_cal))
                self.M_inicial = statistics.median(q[4] for q in self.muestras_cal)
                self.get_logger().info(f'CALIBRADO: origen_mundo≈({x_est:.3f},{y_est:.3f}), '
                                       f'ancho={self.M_inicial:.3f} m; sin ground truth')
                self.cambiar('PASILLO')
                self.diagnostico_desde = ahora
            elif ahora-self.creado>MAX_INICIO:
                self.fallo('No se completó calibración de paredes iniciales')
            return

        # El cálculo de rumbo con derecha SOLO procede en estados que siguen pared.
        estados_pared = ('PASILLO','APROXIMACION','RECUPERACION','CONTINUACION')
        if estado in estados_pared and (linea is None or etL is None or dR is None):
            self.fallo('Pared derecha actual no confiable')
            return

        if estado in ('PASILLO','APROXIMACION','RECUPERACION','CONTINUACION'):
            ref = self.referencia_odom if estado in ('PASILLO','APROXIMACION') else self.referencia_recup
            etO = wrap(yaw-ref)
            dif = abs(wrap(etL-etO))
            if nuevo_scan:
                self.alertas = self.alertas + 1 if dif>COHERENCIA else 0
            if dif>RECHAZO or self.alertas>=3:
                self.fallo('Incoherencia de orientación LiDAR/odometría')
                return
            if abs(etL)>math.radians(15):
                self.fallo('Error angular excesivo para avance')
                return
            if linea[0]<=DISTANCIA_SEGURA:
                self.fallo('Pared derecha demasiado cercana')
                return
            if frente is None:
                self.fallo('Sin lectura frontal en avance')
                return
            if estado in ('PASILLO','APROXIMACION') and self.estados_apertura['derecha'].abierto:
                self.fallo('Apertura derecha inesperada')
                return
            ey, modo = self.error_lateral(estado, dR)
            if ey is None or abs(ey)>0.14:
                self.fallo('Error lateral ausente o superior a 14 cm')
                return
            theta_obj, w = velocidad_angular(ey, etL)
            v = V_PASILLO if estado in ('PASILLO','CONTINUACION') else V_APROX
            if dif>COHERENCIA:
                v=min(v,V_DISCREPANCIA)

            if estado == 'PASILLO':
                detector = self.estados_apertura['izquierda']
                if detector.abierto and len(detector.anchos_confirmados)>=3:
                    M = mediana(detector.anchos_confirmados)
                    if M is None or not (0.70<=M<=0.90):
                        self.fallo('Apertura detectada con ancho fuera de rango')
                        return
                    self.M_nuevo = M  # congelar primer ancho confirmado
                    self.get_logger().info(f'APERTURA IZQUIERDA: M_nuevo={M:.3f} m; aproximación lenta')
                    self.cambiar('APROXIMACION')
                    v = V_APROX
                elif (frente+OFFSET_LIDAR_X)*math.cos(etL)<0.70:
                    self.fallo('Se aproximó al frente sin apertura confirmada')
                    return
            if self.estado == 'APROXIMACION':
                d_centro=(frente+OFFSET_LIDAR_X)*math.cos(etL)
                objetivo=self.M_nuevo/2+UMBRAL_PARADA_CENTRO
                restante=d_centro-objetivo
                if restante<=0:
                    self.orden_parada_desde=ahora
                    self.cambiar('PARADA_PRE_GIRO', f'd_centro={d_centro:.3f}, objetivo={objetivo:.3f}')
                    self.publicar(0,0)
                    self.registrar(ey,etL,etO,dif,modo,0.,0.)
                    return
                if restante<0.07:
                    v=min(v,0.015)
            if estado == 'RECUPERACION':
                pos=self.odom.pose.pose.position
                desde=self.ref_recup_xy_inicio
                avance=math.hypot(pos.x-desde[0],pos.y-desde[1])
                if avance>MAX_RECUP or ahora-self.ref_recup_t_inicio>MAX_RECUP_TIEMPO:
                    self.fallo('Recuperación sin confirmar dentro del límite de avance/tiempo')
                    return
                # La estabilidad se confirma solo usando nuevos barridos.
                if nuevo_scan:
                    estable=(abs(ey)<=TOL_LATERAL and abs(etL)<=TOL_ANGULO
                            and dif<=COHERENCIA)
                    self.estables=self.estables+1 if estable else 0
                if self.estables>=BARRIDOS_ESTABLES:
                    self.recuperacion_confirmada=True
                    self.get_logger().info('RECUPERACIÓN CONFIRMADA: 5 barridos consecutivos')
                    self.alertas=0
                    if self.hasta=='recuperacion':
                        self.orden_parada_desde=ahora
                        self.cambiar('PARADA_FINAL', 'Meta de ensayo: recuperación')
                        self.publicar(0,0)
                        return
                    # El historial frontal de la esquina no pertenece al
                    # avance final: iniciar el filtro con barridos nuevos.
                    self.frentes.clear()
                    self.cambiar('CONTINUACION', 'Se mantienen estimadores y control de centrado; filtro frontal reiniciado')
                    v=V_PASILLO
            if self.estado == 'CONTINUACION':
                # Misma parada de la fase 1: emergencia por barrido actual
                # y parada normal por mediana temporal de cinco barridos.
                # Las lecturas se incorporan una vez por /scan en recibir_scan.
                parar, razon, umbral, emergencia = criterio_parada_frontal(
                    frente, self.frentes, self.M_nuevo)
                if umbral is None:
                    self.fallo('Sin umbral frontal válido durante continuación')
                    return
                # La emergencia no espera los cinco barridos; la decisión
                # normal se toma solo al disponer de cinco nuevos barridos.
                if parar:
                    self.orden_parada_desde=ahora
                    self.cambiar('PARADA_FINAL',
                                 f'{razon}: frente={frente:.3f} m, '
                                 f'mediana={statistics.median(self.frentes):.3f} m, '
                                 f'umbral={umbral:.3f} m, emergencia={emergencia:.3f} m')
                    self.publicar(0,0)
                    self.registrar(ey,etL,etO,dif,modo,0.,0.,motivo=razon)
                    return
                # Reducir velocidad antes de la parada. La desaceleración
                # no sustituye el límite de seguridad de 0.25 m.
                distancia_restante=frente-umbral
                if distancia_restante<0.10:
                    v=min(v,0.015)
                elif distancia_restante<0.20:
                    v=min(v,0.025)
            self.ultimo_plan=(v,w)
            self.publicar(v,w)
            if nuevo_scan:
                self.registrar(ey,etL,etO,dif,modo,v,w)
            if not self.mover and self.diagnostico_desde is not None:
                if ahora-self.diagnostico_desde>=DIAGNOSTICO_SEGUNDOS:
                    self.finalizar('Diagnóstico pasivo completo: NO hubo movimiento')
            return

        if estado in ('PARADA_PRE_GIRO','PARADA_POST_GIRO','PARADA_FINAL'):
            self.publicar(0,0)
            if ahora-self.orden_parada_desde>3.0:
                self.fallo('No se confirmó reposo tras orden de parada')
                return
            if ahora-self.orden_parada_desde<REPOSO_MINIMO or not quieto:
                return
            if estado=='PARADA_PRE_GIRO':
                if self.hasta=='aproximacion':
                    self.finalizar('Meta de integración: aproximación terminada, sin giro')
                else:
                    self.comprobar_giro_racha=0
                    self.cambiar('COMPROBAR_GIRO')
            elif estado=='PARADA_POST_GIRO':
                if self.hasta=='giro':
                    self.finalizar('Meta de integración: giro completado, sin avance posterior')
                else:
                    self.muestras_post=[]
                    self.derechas.clear()
                    self.pares_bilaterales.clear()
                    self.racha_bilateral=0
                    self.dos_paredes=False
                    self.alertas=0
                    self.cambiar('CALIBRAR_RECUPERACION')
            else:
                self.finalizar('Navegación L concluida y robot detenido')
            return

        if estado=='COMPROBAR_GIRO':
            self.publicar(0,0)
            if not quieto:
                self.fallo('Robot debe estar quieto antes de girar')
                return
            if ubicacion is None:
                self.fallo('No hay localización nominal para comprobar giro')
                return
            # Esta ventana proviene del mundo SDF específico, NO de un mapa genérico.
            x,y=ubicacion
            x_obj=X_FRENTE-(self.M_nuevo/2+UMBRAL_PARADA_CENTRO)
            yaw_mundo=wrap(yaw+self.giro_mapa)
            if (abs(x-x_obj)>0.10 or abs(y)>0.12 or
                    abs(yaw_mundo)>math.radians(10) or
                    distancia_minima_mapa(ubicacion)<0.30 or self.min_lidar<0.30):
                self.fallo('Geometría/posición insuficiente para autorizar giro in situ')
                return
            if nuevo_scan:
                self.comprobar_giro_racha+=1
            if self.comprobar_giro_racha>=BARRIDOS_GIRO_SEGURO:
                self.giro_yaw_inicio=yaw
                p=self.odom.pose.pose.position
                self.giro_odo_xy_inicio=(p.x,p.y)
                self.cambiar('GIRANDO', 'Rotación relativa izquierda +90°, v=0')
            return

        if estado=='GIRANDO':
            if ahora-self.estado_desde>MAX_GIRO_TIEMPO:
                self.fallo('Giro excedió 15 segundos')
                return
            progreso=wrap(yaw-self.giro_yaw_inicio)
            if progreso>math.radians(105) or progreso<-math.radians(3):
                self.fallo('Giro en dirección no permitida o >105°')
                return
            w,completo=velocidad_de_giro_relativo(progreso,+1)
            if completo:
                self.orden_parada_desde=ahora
                self.cambiar('PARADA_POST_GIRO',f'giro odométrico={math.degrees(progreso):.3f}°')
                self.publicar(0,0)
                return
            # Aunque el robot gire, debe seguir libre según sensor + mapa.
            if self.min_lidar<0.30 or distancia_minima_mapa(ubicacion)<0.30:
                self.fallo('Giro: radio de seguridad <0.30 m')
                return
            self.publicar(0.,w)
            if nuevo_scan:
                self.registrar(v=0.,w=w,modo='giro_izquierda')
            return

        if estado=='CALIBRAR_RECUPERACION':
            self.publicar(0,0)
            if not quieto:
                self.fallo('Robot no quedó quieto para calibrar después del giro')
                return
            if ahora-self.estado_desde>MAX_INICIO:
                self.fallo('Calibración de recuperación agotó el tiempo')
                return
            if nuevo_scan and linea is not None and etL is not None and dR is not None:
                yaw_mundo=wrap(yaw+self.giro_mapa)
                # La odometría puede desviar ~1.55° respecto a Gazebo (ensayo previo).
                # Verificar además la pared nueva, no suponer que el giro fue perfecto.
                x_por_pared=X_FRENTE-dR
                if (abs(wrap(yaw_mundo-math.pi/2))>math.radians(10) or
                        abs(etL)>math.radians(12) or
                        abs(ubicacion[0]-x_por_pared)>0.10):
                    self.fallo('Orientación/localización post-giro incoherente con nueva pared derecha')
                    return
                self.muestras_post.append(wrap(yaw-etL))
            if len(self.muestras_post)>=N_CALIBRACION:
                self.referencia_recup=wrap(statistics.median(self.muestras_post))
                p=self.odom.pose.pose.position
                self.ref_recup_xy_inicio=(p.x,p.y)
                self.ref_recup_t_inicio=ahora
                self.alertas=0
                self.estables=0
                self.cambiar('RECUPERACION')
            return

        self.fallo('Estado desconocido: '+str(estado))

    def cerrar(self):
        if self.pub is not None:
            for _ in range(15):
                self.publicar(0,0)
                if rclpy.ok():
                    rclpy.spin_once(self, timeout_sec=0.03)
        self.archivo.close()
        self.get_logger().info(f'CSV: {self.ruta_csv}')
        self.get_logger().info(f'RESULTADO: {self.resultado or "Interrumpido"}')


def main():
    parser=argparse.ArgumentParser(description='Integrador ROS 2 para esquina L')
    modo=parser.add_mutually_exclusive_group()
    modo.add_argument('--diagnostico', action='store_true',help='Sólo lectura, sin /cmd_vel (por defecto)')
    modo.add_argument('--mover', action='store_true',help='Autoriza movimiento REAL en Gazebo')
    parser.add_argument('--hasta',choices=('aproximacion','giro','recuperacion','final'),
                        default='aproximacion',help='Meta de esta ejecución (defecto: aproximacion)')
    args,extras=parser.parse_known_args()
    rclpy.init(args=extras)
    nodo=NavegacionL(mover=args.mover,hasta=args.hasta)
    try:
        while rclpy.ok() and not nodo.finalizado:
            rclpy.spin_once(nodo,timeout_sec=0.02)
            nodo.control()
            time.sleep(0.01)
    except KeyboardInterrupt:
        nodo.get_logger().warn('Interrupción Ctrl+C')
    except Exception as exc:
        nodo.get_logger().error('Excepción: '+repr(exc))
        nodo.publicar(0,0)
        raise
    finally:
        nodo.cerrar()
        fallo=nodo.estado=='FALLO'
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 1 if fallo else 0


if __name__=='__main__':
    raise SystemExit(main())
