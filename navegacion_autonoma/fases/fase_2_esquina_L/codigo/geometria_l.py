"""Geometría y control PUROS de la esquina L, sin dependencia de ROS.

Las superficies corresponden exclusivamente a `escenarios/esquina_l.sdf`.
Las distancias a los segmentos representan una COMPROBACIÓN NOMINAL
basada en un marco mundo estimado (LiDAR+odometría); no son un sistema
certificado de evitación de colisiones ni verdad-terreno de Gazebo.
"""
import math

ANCHO = 0.80
X_FRENTE = 3.0
X_INTERIOR = 2.2
X_CENTRO_NUEVO = (X_FRENTE + X_INTERIOR) / 2
OFFSET_LIDAR_X = -0.035
R_RADIO = 0.15
RESERVA_ROBOT = 0.05
RESERVA_ADICIONAL = 0.05
DISTANCIA_SEGURA = R_RADIO + RESERVA_ROBOT + RESERVA_ADICIONAL  # 0.25 m

# Los cinco segmentos interiores extraídos del SDF adjunto (pared con espesor).
SEGMENTOS = (
    ((-0.50, 0.40), (2.20, 0.40)),
    ((-0.50, -0.40), (3.00, -0.40)),
    ((2.20, 0.40), (2.20, 3.00)),
    ((3.00, -0.40), (3.00, 3.00)),
    ((2.20, 3.00), (3.00, 3.00)),
)


def wrap(angulo):
    return (angulo + math.pi) % (2 * math.pi) - math.pi


def limitar(x, minimo, maximo):
    return min(max(x, minimo), maximo)


def distancia_a_segmento(centro, a, b):
    """Proyección ortogonal recortada al segmento AB."""
    px, py = centro
    ax, ay = a
    bx, by = b
    vx, vy = bx - ax, by - ay
    den = vx*vx + vy*vy
    if den == 0:
        return math.hypot(px-ax, py-ay)
    t = limitar(((px-ax)*vx + (py-ay)*vy) / den, 0.0, 1.0)
    return math.hypot(px-(ax+t*vx), py-(ay+t*vy))


def distancia_minima_mapa(centro):
    return min(distancia_a_segmento(centro, a, b) for a, b in SEGMENTOS)


def pertenece_a_pasillos(centro):
    x, y = centro
    inicial = -0.50 <= x <= 3.00 and -0.40 <= y <= 0.40
    nuevo = 2.20 <= x <= 3.00 and 0.40 <= y <= 3.00
    return inicial or nuevo


def transformar_desplazamiento(origen_mundo, origen_odom, angulo_mundo_menos_odom, odom_actual):
    dx, dy = odom_actual[0] - origen_odom[0], odom_actual[1] - origen_odom[1]
    co, si = math.cos(angulo_mundo_menos_odom), math.sin(angulo_mundo_menos_odom)
    return origen_mundo[0] + co*dx-si*dy, origen_mundo[1] + si*dx+co*dy


def distancia_minima_puntos_lidar(scan):
    """Separación del CENTRO del robot a puntos finitos de LaserScan.

    El LiDAR se encuentra 3.5 cm detrás del centro, por eso el centro en
    el marco LiDAR es (+0.035, 0). Un muestreo discreto de puntos no prueba
    que el espacio entre rayos sea libre; utilizar además el mapa nominal.
    """
    mejores = []
    cx_lidar = -OFFSET_LIDAR_X
    for i, r in enumerate(scan.ranges):
        if not math.isfinite(r) or not scan.range_min <= r <= scan.range_max:
            continue
        a = scan.angle_min + i * scan.angle_increment
        mejores.append(math.hypot(float(r)*math.cos(a)-cx_lidar,
                                   float(r)*math.sin(a)))
    return min(mejores) if mejores else None


def estimacion_inicio(frente_lidar, d_derecha, rumbo_lidar):
    """Localización nominal inicial en SDF, con +X corredor inicial.

    Calibración basada en x_f=3 m, y_pared_derecha=-0.4 m.
    El mapa no debe emplearse si la escena, paredes o origen han cambiado.
    """
    d_centro = (frente_lidar + OFFSET_LIDAR_X) * math.cos(rumbo_lidar)
    return X_FRENTE-d_centro, d_derecha-ANCHO/2


def rumbo_objetivo(e_y, k_y=2.0, k_theta=1.0):
    return limitar(k_y / k_theta * e_y, -math.radians(10), math.radians(10))


def velocidad_angular(e_y, e_theta):
    th = rumbo_objetivo(e_y)
    w = limitar(1.0*(th-e_theta), -0.30, 0.30)
    if abs(e_y) < 0.005 and abs(e_theta) < math.radians(0.5):
        w = 0.0
    return th, w


def velocidad_de_giro_relativo(giro_relativo, sentido=+1):
    """Control de giro validado: 0.30 / 0.10 rad/s, umbral ±1°."""
    progreso = sentido * giro_relativo
    restante = math.pi / 2 - progreso
    if restante <= math.radians(1):
        return 0.0, True
    if restante <= math.radians(10):
        return sentido * 0.10, False
    return sentido * 0.30, False
