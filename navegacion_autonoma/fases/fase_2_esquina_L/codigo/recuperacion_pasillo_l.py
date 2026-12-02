#!/usr/bin/env python3
"""Fase 2.5 — Recuperación tras giro a la izquierda (estimador dual validado).

ROS 2 Jazzy / Gazebo Harmonic / TurtleBot3 Burger, únicamente simulación.

Reutiliza la ley de centrado de la Fase 1 (rumbo objetivo saturado a ±10°)
y el ajuste de pared derecha de la Fase 2.2. En la entrada de la L, la
pared izquierda del corredor NUEVO puede aún no ser visible lateralmente.
La estimación lateral cambia a dos paredes solo tras cinco barridos con
segmentos consistentes en ancho y paralelismo; vuelve de inmediato a
pared derecha si se pierde la validación geométrica.

--diagnostico (por defecto) NO crea publicador /cmd_vel y NO mueve el robot.
--mover habilita como máximo 0.55 m de desplazamiento odométrico neto
        desde el arranque (o el valor indicado en --distancia-max).
        No contiene código para ejecutar otro giro.
Se confirma recuperación con cinco barridos consecutivos, incluso si el
robot ya está centrado al iniciar. En diagnóstico se informa la confirmación
sin publicar ni crear /cmd_vel.

No reemplaza a un sistema de evitación de obstáculos; usar SOLO en el mundo
esquina_l.sdf, observando Gazebo y con el robot físicamente orientado hacia +Y.
"""

import argparse
import csv
import math
import os
import sys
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

# Mismas ganancias y límites fundamentales que la Fase 1.
K_Y = 2.0                  # (rad/s)/m
K_THETA = 1.0              # 1/s
THETA_OBJ_MAX = math.radians(10.0)
OMEGA_MAX = 0.30            # rad/s
V_RECUP = 0.025             # m/s, ensayo lento
V_PRECAUCION = 0.0125      # m/s, desacuerdo angular temporal

# Supervisión angular de dos fuentes, acordada en la Fase 2.2.
DELTA_COHERENCIA = math.radians(5.0)
DELTA_RECHAZO = math.radians(10.0)
MAX_MUESTRAS_DISCREPANTES = 3

# Límites conservadores para esta PRIMERA prueba de recuperación.
MIN_OBSTACULO_LIDAR = 0.25  # m, 0.20 envolvente + 0.05 extra
MIN_PARED_DERECHA = 0.25    # m
MIN_FRENTE = 0.45          # m, no avanzar hacia pared frontal demasiado cercana
MAX_ERROR_LATERAL = 0.14   # m
MAX_ERROR_RUMBO = math.radians(15)
MAX_YAW_ODOM_INICIAL = math.radians(25)  # respecto a +90°; solo mundo de prueba
MAX_EDAD = 0.80             # s: detenerse al perder datos frescos
MAX_ESPERA_INICIAL = 12.0  # s
MAX_DURACION_MOVIMIENTO = 65.0  # s
PERIODO_CONTROL = 0.05     # s
N_MEDIANA = 5
DURACION_DIAGNOSTICO = 9.0 # s

# Condición de éxito provisional de la prueba, evaluada en 5 barridos diferentes.
TOL_LATERAL = 0.012       # m
TOL_ORIENTACION = math.radians(2)
BARRIDOS_ESTABLES = 5
# Habilitar estimador con ambas paredes tras barridos GEOMÉTRICAMENTE compatibles.
BARRIDOS_DOBLE_PARED = 5
TOL_ANCHO_DOBLE = 0.050  # m: |(dL+dR) - ancho_nuevo|; discrimina la esquina
TOL_PARALELISMO = math.radians(5.0)
MIN_INLIERS_IZQUIERDA = 15


def wrap(theta):
    return (theta + math.pi) % (2 * math.pi) - math.pi


def limitar(v, a, b):
    return min(max(v, a), b)


def yaw_odom(msg):
    q = msg.pose.pose.orientation
    return math.atan2(2.0*(q.w*q.z + q.x*q.y),
                      1.0 - 2.0*(q.y*q.y + q.z*q.z))


def puntos_sector(scan, ini, fin):
    for i, r in enumerate(scan.ranges):
        ang = (math.degrees(scan.angle_min + i * scan.angle_increment) % 360)
        if ini <= ang <= fin and math.isfinite(r) and scan.range_min <= r <= scan.range_max:
            yield math.radians(ang), float(r)


def distancia_frontal(scan):
    valores = []
    for i, r in enumerate(scan.ranges):
        deg = (math.degrees(scan.angle_min + i * scan.angle_increment) % 360)
        if (deg <= 4.0 or deg >= 356.0) and math.isfinite(r) and scan.range_min <= r <= scan.range_max:
            valores.append(float(r))
    return statistics.median(valores) if len(valores) >= 3 else None


def distancia_minima_visible(scan):
    validos = [float(r) for r in scan.ranges
               if math.isfinite(r) and scan.range_min <= r <= scan.range_max]
    return min(validos) if validos else None


def distancia_pared_izquierda(scan):
    """Sólo informativa, NO se usa para dirigir el robot mientras entra en la L."""
    ds = [r * math.sin(a) for a, r in puntos_sector(scan, 80, 100)
          if 0.20 < r * math.sin(a) < 0.70]
    return statistics.median(ds) if len(ds) >= 8 else None


# Diagnóstico SOLO observacional. Apagado por defecto; no modifica umbrales,
# selección de puntos, velocidad ni criterios de parada del controlador.
_ultimo_rechazo_derecha = (None, float('-inf'))


def _diagnosticar_rechazo_derecha(motivo, **datos):
    """Informa la causa del rechazo sin inundar la terminal (máx. ~1/s por motivo)."""
    global _ultimo_rechazo_derecha
    if os.environ.get('DIAGNOSTICO_PARED_DERECHA', '0') != '1':
        return
    ahora = time.monotonic()
    previo, instante = _ultimo_rechazo_derecha
    if motivo == previo and ahora - instante < 1.0:
        return
    _ultimo_rechazo_derecha = (motivo, ahora)
    detalles = ' | '.join(f'{clave}={valor}' for clave, valor in datos.items())
    print(f'[DIAGNOSTICO PARED DERECHA] RECHAZO: {motivo}'
          + (f' | {detalles}' if detalles else ''), file=sys.stderr, flush=True)


def recta_pared_derecha(scan):
    """Mismo ajuste de pared derecha usado en la aproximación de la Fase 2.2.

    Línea en marco LiDAR: y=m*x+b. e_theta=-atan(m).
    Distancia perpendicular referida al centro del robot, no al LiDAR.
    El diagnóstico opcional únicamente informa la causa de cada rechazo.
    """
    pts = []
    for a, r in puntos_sector(scan, 235, 285):
        x, y = r * math.cos(a), r * math.sin(a)
        if -0.75 < y < -0.20:
            pts.append((x, y))

    def ajustar(points, etapa):
        if len(points) < 15:
            _diagnosticar_rechazo_derecha('puntos_insuficientes',
                                         etapa=etapa, puntos=len(points), minimo=15)
            return None
        xs, ys = [p[0] for p in points], [p[1] for p in points]
        extension = max(xs) - min(xs)
        if extension < 0.15:
            _diagnosticar_rechazo_derecha('extension_longitudinal_insuficiente',
                                         etapa=etapa, puntos=len(points),
                                         extension_m=round(extension, 4), minimo_m=0.15)
            return None
        xm, ym = statistics.mean(xs), statistics.mean(ys)
        sxx = sum((x-xm)**2 for x in xs)
        if sxx < 1e-8:
            _diagnosticar_rechazo_derecha('varianza_longitudinal_insuficiente',
                                         etapa=etapa, puntos=len(points),
                                         sxx=round(sxx, 10), minimo=1e-8)
            return None
        m = sum((x-xm)*(y-ym) for x,y in points)/sxx
        b = ym - m*xm
        return m, b

    primero = ajustar(pts, 'primer_ajuste')
    if primero is None:
        return None
    m, b = primero
    inliers = [(x, y) for x, y in pts if abs(y-(m*x+b)) < 0.035]
    segundo = ajustar(inliers, 'segundo_ajuste')
    if segundo is None:
        return None
    m, b = segundo
    # El centro del modelo está +0.035 m delante del LiDAR (su +X local).
    centro_x_en_lidar = 0.035
    dR = abs(m*centro_x_en_lidar + b)/math.sqrt(1.0+m*m)
    e_theta = -math.atan(m)
    if not (0.15 < dR < 0.70 and abs(e_theta) < math.radians(30)):
        if not (0.15 < dR < 0.70):
            motivo = 'distancia_fuera_de_limites'
        else:
            motivo = 'orientacion_fuera_de_limites'
        _diagnosticar_rechazo_derecha(motivo, puntos=len(pts),
                                     inliers=len(inliers),
                                     distancia_m=round(dR, 4),
                                     orientacion_grados=round(math.degrees(e_theta), 3),
                                     limite_distancia_m='(0.15, 0.70)',
                                     limite_orientacion_grados=30)
        return None
    return dR, e_theta, len(inliers)


def recta_pared_izquierda(scan):
    """Ajusta la pared izquierda del pasillo NUEVO, no un rayo aislado.

    Espejo del ajuste de pared derecha: sector lateral 75°–125°,
    mínimos 15 inliers y extensión longitudinal suficiente. Devuelve
    (distancia perpendicular desde el centro, ángulo, cantidad de inliers).
    La fiabilidad para controlar depende ADEMÁS de la coherencia con derecha.
    """
    pts = []
    for a, r in puntos_sector(scan, 75, 125):
        x, y = r * math.cos(a), r * math.sin(a)
        if 0.20 < y < 0.75:
            pts.append((x, y))

    def ajustar(points):
        if len(points) < MIN_INLIERS_IZQUIERDA:
            return None
        xs = [x for x, _ in points]
        if max(xs) - min(xs) < 0.15:
            return None
        xm = statistics.mean(xs)
        ym = statistics.mean(y for _, y in points)
        sxx = sum((x-xm)**2 for x, _ in points)
        if sxx < 1e-8:
            return None
        m = sum((x-xm)*(y-ym) for x, y in points)/sxx
        b = ym-m*xm
        return m, b

    primero = ajustar(pts)
    if primero is None:
        return None
    m, b = primero
    inliers = [(x, y) for x, y in pts if abs(y-(m*x+b)) < 0.035]
    segundo = ajustar(inliers)
    if segundo is None:
        return None
    m, b = segundo
    # Mismo origen de referencia que la distancia de la pared derecha.
    centro_x_en_lidar = 0.035
    dL = abs(m*centro_x_en_lidar + b)/math.sqrt(1.0+m*m)
    e_theta = -math.atan(m)
    if not (0.15 < dL < 0.70 and abs(e_theta) < math.radians(30)):
        return None
    return dL, e_theta, len(inliers)


def paredes_compatibles(derecha, izquierda, ancho):
    """Valida dos rectas paralelas y un ancho coherente con el estimado.

    La pared izquierda debe estar realmente en su lado; eso se verifica
    por sector y signo de y al ajustarla en recta_pared_izquierda().
    """
    if derecha is None or izquierda is None:
        return False
    dR, angR, _ = derecha
    dL, angL, _ = izquierda
    return (MIN_PARED_DERECHA < dR < 0.70 and
            MIN_OBSTACULO_LIDAR < dL < 0.70 and
            abs(dL+dR-ancho) <= TOL_ANCHO_DOBLE and
            abs(wrap(angL-angR)) <= TOL_PARALELISMO)


class RecuperacionPasilloL(Node):
    def __init__(self, mover=False, distancia_max=0.55, ancho_nuevo=0.794):
        super().__init__('recuperacion_pasillo_l_fase2')
        self.mover = mover
        self.distancia_max = distancia_max
        self.ancho_nuevo = ancho_nuevo  # Desde la medición confirmada de la etapa 2.2
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10) if mover else None
        self.create_subscription(LaserScan, '/scan', self.recibir_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.recibir_odom, 10)
        self.scan = None
        self.odom = None
        self.t_scan = None
        self.t_odom = None
        self.paredes = deque(maxlen=N_MEDIANA)
        self.pares_validados = deque(maxlen=BARRIDOS_DOBLE_PARED)
        self.racha_doble = 0
        self.dos_paredes = False
        self.ultima_pared_izquierda = None
        self.ultima_pareja_valida = False
        self.scan_id = 0
        self.scan_id_evaluado = -1
        self.referencias = []
        self.ref_heading = None
        self.inicio_pose_odom = None
        self.inicio_movimiento = None
        self.creado = time.monotonic()
        self.t_primera_observacion = None
        self.t_ultimo_log = 0.0
        self.t_orden_parada = None
        self.racha_estabilidad = 0
        self.racha_desacuerdo = 0
        self.estado = 'CALIBRACION'
        self.terminado = False
        self.motivo = None
        self.motivo_asentamiento = None
        self.diagnostico_exito_reportado = False
        self.barridos_preinicio = 0
        self.preinicio_verificado = not mover
        self.ultimo_control = (0.0,0.0)

        ruta = Path(__file__).resolve().parent / 'resultados_fase2'
        ruta.mkdir(parents=True, exist_ok=True)
        nombre = ('recuperacion_movimiento_' if mover else 'recuperacion_diagnostico_')
        self.csv_path = ruta / (nombre + datetime.now().strftime('%Y%m%d_%H%M%S') + '.csv')
        self.csv_file = self.csv_path.open('w', newline='', encoding='utf-8')
        self.campos = ['t_s','estado','modo','scan_id','x_odom_m','y_odom_m','yaw_odom_deg',
                       'avance_odom_m','derecha_m','izquierda_informativa_m','frente_m',
                       'distancia_minima_m','e_y_m','e_theta_lidar_deg','e_theta_odom_deg',
                       'desacuerdo_deg','theta_obj_deg','v_plan_m_s','w_plan_rad_s',
                       'v_cmd_m_s','w_cmd_rad_s','inliers_derecha','estables','discrepancias',
                       'modo_estimacion','izquierda_ajustada_m','ancho_observado_m',
                       'paralelismo_deg','rachas_doble_pared','recuperacion_confirmada']
        self.writer = csv.DictWriter(self.csv_file, fieldnames=self.campos)
        self.writer.writeheader()
        self.get_logger().info(
            f'{"MOVIMIENTO ACOTADO" if mover else "DIAGNÓSTICO PASIVO"}: '
            f'máximo {distancia_max:.2f} m; ancho estimado previo={ancho_nuevo:.3f} m; '
            f'giro DESHABILITADO; registro={self.csv_path}'
        )

    def recibir_scan(self, msg):
        self.scan = msg
        self.t_scan = time.monotonic()
        self.scan_id += 1
        estimacion = recta_pared_derecha(msg)
        if estimacion is not None:
            self.paredes.append(estimacion)
        # Si un escaneo pierde la pared, no se reutilizarán datos viejos para avanzar.
        self.ultima_pared_valida = estimacion
        izquierda = recta_pared_izquierda(msg)
        self.ultima_pared_izquierda = izquierda
        pareja_ok = paredes_compatibles(estimacion, izquierda, self.ancho_nuevo)
        self.ultima_pareja_valida = pareja_ok
        if pareja_ok:
            self.racha_doble += 1
            self.pares_validados.append((izquierda[0], estimacion[0]))
            if not self.dos_paredes and self.racha_doble >= BARRIDOS_DOBLE_PARED:
                self.dos_paredes = True
                self.get_logger().info(
                    'DOS PAREDES CONFIRMADAS: usando e_y=(dL-dR)/2 '
                    '(rectas paralelas y ancho compatible)')
        else:
            if self.dos_paredes:
                self.get_logger().warn(
                    'DOBLE PARED DESCARTADA: volviendo a pared derecha; '
                    'no se reutilizan medidas de izquierda anteriores')
            self.dos_paredes = False
            self.racha_doble = 0
            self.pares_validados.clear()

    def recibir_odom(self, msg):
        self.odom = msg
        self.t_odom = time.monotonic()

    def mandar(self, v=0.0, omega=0.0):
        if self.pub is None:
            return
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'
        cmd.twist.linear.x = float(v)
        cmd.twist.angular.z = float(omega)
        self.pub.publish(cmd)
        self.ultimo_control = (float(v), float(omega))

    def otros_publicadores(self):
        try:
            return [p for p in self.get_publishers_info_by_topic('/cmd_vel')
                    if p.node_name != self.get_name()]
        except Exception:
            # Si la comprobación del grafo falla, abortar en lugar de omitirla.
            return [None]

    def detener(self, motivo, fallo=False):
        if self.estado not in ('ASENTAMIENTO','FIN','ABORTO'):
            self.mandar(0,0)
        self.estado = 'ABORTO' if fallo else 'FIN'
        self.motivo = motivo
        self.terminado = True
        (self.get_logger().error if fallo else self.get_logger().info)(f'PARADA: {motivo}')

    def guardar(self, t, dR, etL, ey, etO, dif, theta_obj, v, w, frente, dist_min, infoL, n,
                dL_ajustada=None, ancho_observado=None, paralelismo=None, modo='derecha'):
        od = self.odom.pose.pose.position
        x0,y0 = self.inicio_pose_odom if self.inicio_pose_odom is not None else (od.x,od.y)
        recorrido = math.hypot(od.x-x0, od.y-y0)
        self.writer.writerow(dict(t_s=f'{t-self.creado:.4f}', estado=self.estado,
            modo='mover' if self.mover else 'diagnostico', scan_id=self.scan_id,
            x_odom_m=f'{od.x:.6f}', y_odom_m=f'{od.y:.6f}',
            yaw_odom_deg=f'{math.degrees(yaw_odom(self.odom)):.4f}',
            avance_odom_m=f'{recorrido:.5f}', derecha_m=f'{dR:.4f}',
            izquierda_informativa_m='' if infoL is None else f'{infoL:.4f}',
            frente_m=f'{frente:.4f}', distancia_minima_m=f'{dist_min:.4f}',
            e_y_m=f'{ey:.5f}', e_theta_lidar_deg=f'{math.degrees(etL):.4f}',
            e_theta_odom_deg=f'{math.degrees(etO):.4f}', desacuerdo_deg=f'{math.degrees(dif):.4f}',
            theta_obj_deg=f'{math.degrees(theta_obj):.4f}', v_plan_m_s=f'{v:.4f}',
            w_plan_rad_s=f'{w:.5f}', v_cmd_m_s=f'{self.ultimo_control[0]:.4f}',
            w_cmd_rad_s=f'{self.ultimo_control[1]:.5f}', inliers_derecha=n,
            estables=self.racha_estabilidad, discrepancias=self.racha_desacuerdo,
            modo_estimacion=modo,
            izquierda_ajustada_m='' if dL_ajustada is None else f'{dL_ajustada:.4f}',
            ancho_observado_m='' if ancho_observado is None else f'{ancho_observado:.4f}',
            paralelismo_deg='' if paralelismo is None else f'{math.degrees(paralelismo):.3f}',
            rachas_doble_pared=self.racha_doble,
            recuperacion_confirmada=int(self.racha_estabilidad>=BARRIDOS_ESTABLES)))
        self.csv_file.flush()

    def iterar(self):
        now = time.monotonic()
        if self.scan is None or self.odom is None:
            if now-self.creado>MAX_ESPERA_INICIAL:
                self.detener('No se recibió /scan y /odom', fallo=True)
            else:
                self.mandar(0,0)
            return
        if self.t_scan is None or self.t_odom is None or now-self.t_scan>MAX_EDAD or now-self.t_odom>MAX_EDAD:
            self.detener('Datos de LiDAR u odometría obsoletos', fallo=True)
            return
        if getattr(self, 'ultima_pared_valida', None) is None:
            self.detener('No se puede estimar la pared derecha ACTUAL', fallo=True)
            return
        frente, dist_min = distancia_frontal(self.scan), distancia_minima_visible(self.scan)
        if frente is None or dist_min is None:
            self.detener('No hay rango frontal o distancias de seguridad válidos', fallo=True)
            return
        if len(self.paredes) < N_MEDIANA:
            self.mandar(0,0)
            return
        dR = statistics.median(p[0] for p in self.paredes)
        etL = statistics.median(p[1] for p in self.paredes)
        n = self.ultima_pared_valida[2]
        infoL = distancia_pared_izquierda(self.scan)
        izquierda_ajustada = self.ultima_pared_izquierda
        dL_ajustada = izquierda_ajustada[0] if izquierda_ajustada else None
        ancho_observado = (dL_ajustada + self.ultima_pared_valida[0]) if izquierda_ajustada else None
        paralelismo = (abs(wrap(izquierda_ajustada[1] - self.ultima_pared_valida[1]))
                       if izquierda_ajustada else None)
        if dR <= MIN_PARED_DERECHA or dist_min <= MIN_OBSTACULO_LIDAR or frente <= MIN_FRENTE:
            self.detener('Distancia a obstáculo, derecha o frente insuficiente', fallo=True)
            return
        if abs(etL) >= MAX_ERROR_RUMBO:
            self.detener('Error de rumbo respecto a pared derecha excesivo', fallo=True)
            return
        if self.mover and self.otros_publicadores():
            self.detener('Existe otro publicador en /cmd_vel', fallo=True)
            return

        yaw = yaw_odom(self.odom)
        quieto = abs(self.odom.twist.twist.linear.x)<0.005 and abs(self.odom.twist.twist.angular.z)<0.02
        if self.estado == 'CALIBRACION':
            if not quieto:
                self.detener('Para calibrar el robot debe iniciar completamente detenido', fallo=True)
                return
            # En este mundo, antes de moverse, orientación global debería estar hacia +Y.
            if self.mover and abs(wrap(yaw - math.pi/2)) > MAX_YAW_ODOM_INICIAL:
                self.detener('La orientación odométrica inicial no apunta hacia +Y; verificar pose Gazebo', fallo=True)
                return
            if self.scan_id != self.scan_id_evaluado:
                self.scan_id_evaluado = self.scan_id
                self.referencias.append(wrap(yaw-etL))
            if len(self.referencias) < N_MEDIANA:
                if now-self.creado>MAX_ESPERA_INICIAL:
                    self.detener('No se pudo calibrar la orientación con pared derecha', fallo=True)
                else:
                    self.mandar(0,0)
                return
            self.ref_heading = wrap(statistics.median(self.referencias))
            self.inicio_pose_odom = (self.odom.pose.pose.position.x, self.odom.pose.pose.position.y)
            self.inicio_movimiento = now
            self.estado = 'RECUPERACION'
            if self.dos_paredes and len(self.pares_validados) == BARRIDOS_DOBLE_PARED:
                ey_cal = (statistics.median(par[0] for par in self.pares_validados)
                          - statistics.median(par[1] for par in self.pares_validados))/2.0
                modo_cal = 'dos_paredes'
            else:
                ey_cal = self.ancho_nuevo/2-dR
                modo_cal = 'derecha'
            self.get_logger().info(
                f'CALIBRACIÓN: referencia odom={math.degrees(self.ref_heading):+.2f}°, '
                f'modo={modo_cal}, dR={dR:.3f} m, e_y={ey_cal:+.3f} m, '
                f'e_theta_L={math.degrees(etL):+.2f}°, '
                f'pared izquierda informativa={infoL if infoL is not None else "NO DISPONIBLE"}'
            )

        etO = wrap(yaw-self.ref_heading)
        dif = abs(wrap(etL-etO))
        # Usar SOLO pares que pasaron el filtro geométrico en barridos
        # recientes: nunca sumar una pared izquierda obsoleta.
        if self.dos_paredes and len(self.pares_validados) == BARRIDOS_DOBLE_PARED:
            dL_filtrada = statistics.median(par[0] for par in self.pares_validados)
            dR_filtrada = statistics.median(par[1] for par in self.pares_validados)
            ey = (dL_filtrada-dR_filtrada)/2.0
            modo_estimacion = 'dos_paredes'
        else:
            ey = self.ancho_nuevo/2-dR
            modo_estimacion = 'derecha'
        theta_obj = limitar(K_Y/K_THETA*ey, -THETA_OBJ_MAX, THETA_OBJ_MAX)
        w = limitar(K_THETA*(theta_obj-etL), -OMEGA_MAX, OMEGA_MAX)
        if abs(ey)<0.005 and abs(etL)<math.radians(0.5):
            w = 0.0
        if abs(ey)>MAX_ERROR_LATERAL or dif>DELTA_RECHAZO:
            self.detener('Error lateral o angular de seguridad excesivo', fallo=True)
            return

        nuevo_scan = self.scan_id != self.scan_id_evaluado
        if nuevo_scan:
            self.scan_id_evaluado = self.scan_id
            self.racha_desacuerdo = self.racha_desacuerdo + 1 if dif>DELTA_COHERENCIA else 0
            pos = self.odom.pose.pose.position
            avance = math.hypot(pos.x-self.inicio_pose_odom[0], pos.y-self.inicio_pose_odom[1])
            estable = abs(ey)<=TOL_LATERAL and abs(etL)<=TOL_ORIENTACION and dif<=DELTA_COHERENCIA
            # Se puede estar recuperado al INICIO del ensayo. La validación
            # no exige movimiento; sí exige cinco barridos diferentes.
            self.racha_estabilidad = self.racha_estabilidad+1 if estable else 0
            if (not self.mover and self.racha_estabilidad >= BARRIDOS_ESTABLES
                    and not self.diagnostico_exito_reportado):
                self.diagnostico_exito_reportado = True
                self.get_logger().info(
                    f'RECUPERACIÓN CONFIRMADA EN DIAGNÓSTICO: '
                    f'{BARRIDOS_ESTABLES} barridos consecutivos; '
                    f'modo={modo_estimacion}; sin movimiento')

        if self.racha_desacuerdo >= MAX_MUESTRAS_DISCREPANTES:
            self.detener('Desacuerdo LiDAR–odometría >5° durante tres barridos', fallo=True)
            return

        pos = self.odom.pose.pose.position
        avance = math.hypot(pos.x-self.inicio_pose_odom[0],pos.y-self.inicio_pose_odom[1])
        if self.estado == 'RECUPERACION' and self.mover:
            # Primera ventana de observación: si ya estaba centrado,
            # permitimos confirmar la recuperación sin iniciar movimiento.
            # Se cuentan solo barridos nuevos, nunca iteraciones del timer.
            if not self.preinicio_verificado:
                if nuevo_scan:
                    self.barridos_preinicio += 1
                if self.barridos_preinicio < BARRIDOS_ESTABLES:
                    self.mandar(0,0)
                    self.guardar(now,dR,etL,ey,etO,dif,theta_obj,0.0,0.0,
                                 frente,dist_min,infoL,n,dL_ajustada,
                                 ancho_observado,paralelismo,modo_estimacion)
                    return
                self.preinicio_verificado = True
                self.get_logger().info(
                    f'VERIFICACIÓN INICIAL: {BARRIDOS_ESTABLES} barridos revisados; '
                    f'estables={self.racha_estabilidad}/{BARRIDOS_ESTABLES}')
            if now-self.inicio_movimiento>MAX_DURACION_MOVIMIENTO:
                self.detener('Se agotó el tiempo máximo de recuperación', fallo=True)
                return
            if avance>=self.distancia_max or self.racha_estabilidad>=BARRIDOS_ESTABLES:
                if self.racha_estabilidad>=BARRIDOS_ESTABLES:
                    self.motivo_asentamiento = (
                        f'Recuperación CONFIRMADA: {BARRIDOS_ESTABLES} barridos '
                        f'estables consecutivos ({modo_estimacion})')
                else:
                    self.motivo_asentamiento = (
                        f'Límite de avance alcanzado ({self.distancia_max:.2f} m); '
                        'NO se confirmó recuperación')
                self.estado = 'ASENTAMIENTO'
                self.t_orden_parada = now
                self.mandar(0,0)
                self.get_logger().info(
                    f'ORDEN PARADA: {self.motivo_asentamiento}; verificando velocidad cero')
                return
        if self.estado == 'ASENTAMIENTO':
            self.mandar(0,0)
            if now-self.t_orden_parada>=0.80:
                if quieto:
                    self.detener(f'{self.motivo_asentamiento}; robot detenido')
                elif now-self.t_orden_parada>=3.0:
                    self.detener('No se confirmó velocidad cero tras detener', fallo=True)
            return

        v = V_RECUP
        if dif>DELTA_COHERENCIA:
            v = V_PRECAUCION
        if self.mover:
            self.mandar(v,w)
        self.guardar(now,dR,etL,ey,etO,dif,theta_obj,v,w,frente,dist_min,infoL,n,
                     dL_ajustada,ancho_observado,paralelismo,modo_estimacion)
        if now-self.t_ultimo_log>=1.0:
            self.t_ultimo_log=now
            self.get_logger().info(
                f'{self.estado}: modo={modo_estimacion}, dR={dR:.3f} m, ey={ey:+.3f} m, '
                f'eθ_L={math.degrees(etL):+.2f}°, '
                f'eθ_O={math.degrees(etO):+.2f}°, dif={math.degrees(dif):.2f}°, '
                f'θ_obj={math.degrees(theta_obj):+.2f}°, '
                f'v_{"cmd" if self.mover else "plan"}={v:.3f} m/s, '
                f'ω_{"cmd" if self.mover else "plan"}={w:+.3f} rad/s, '
                f'frente={frente:.2f} m, avance={avance:.3f} m, '
                f'pared_izq={infoL if infoL is not None else "NO DISPONIBLE"}, '
                f'izq_ajustada={dL_ajustada if dL_ajustada is not None else "NO VALIDADA"}, '
                f'estables={self.racha_estabilidad}/{BARRIDOS_ESTABLES}'
            )
        if not self.mover:
            if self.t_primera_observacion is None:
                self.t_primera_observacion=now
            if now-self.t_primera_observacion>=DURACION_DIAGNOSTICO:
                self.detener('Fin de diagnóstico pasivo; no hubo movimiento')

    def cerrar(self):
        if self.pub is not None:
            for _ in range(12):
                self.mandar(0,0)
                if rclpy.ok():
                    rclpy.spin_once(self, timeout_sec=0.03)
        self.csv_file.close()
        self.get_logger().info(f'CSV: {self.csv_path}')
        self.get_logger().info(f'Resultado: {self.motivo or "Interrumpido"}')


def main():
    parser = argparse.ArgumentParser(description='Recuperación Fase 2.5: pasillo después del giro L')
    flags = parser.add_mutually_exclusive_group()
    flags.add_argument('--diagnostico', action='store_true', help='No publicar /cmd_vel (predeterminado)')
    flags.add_argument('--mover', action='store_true', help='Avance acotado, solamente en Gazebo')
    parser.add_argument('--ancho-nuevo', type=float, required=True,
                        help='Ancho confirmado de la etapa 2.2 en m (p. ej., 0.794)')
    parser.add_argument('--distancia-max', type=float, default=0.55,
                        help='Distancia longitudinal máxima de recuperación en m (0.10 a 0.80)')
    args = parser.parse_args()
    if not 0.10 <= args.distancia_max <= 0.80:
        parser.error('--distancia-max debe estar entre 0.10 y 0.80 m')
    if not 0.65 <= args.ancho_nuevo <= 0.95:
        parser.error('--ancho-nuevo debe estar entre 0.65 y 0.95 m para este mundo')
    rclpy.init()
    node = RecuperacionPasilloL(mover=args.mover, distancia_max=args.distancia_max,
                              ancho_nuevo=args.ancho_nuevo)
    ultimo = 0.0
    try:
        while rclpy.ok() and not node.terminado:
            rclpy.spin_once(node, timeout_sec=0.01)
            now = time.monotonic()
            if now-ultimo >= PERIODO_CONTROL:
                ultimo = now
                node.iterar()
    except KeyboardInterrupt:
        node.get_logger().warn('Interrupción Ctrl+C: publicando parada')
    finally:
        node.cerrar()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
