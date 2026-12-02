#!/usr/bin/env python3
"""Fase 2.1 — Detector PASIVO de aperturas con estimación del borde.

Entorno de ensayo: ROS 2 Jazzy, TurtleBot3 Burger, pasillo en L.
Solo escucha /scan: no publica /cmd_vel, no conduce ni autoriza giros.

La transición detectada entre anomalía y pared compatible NO garantiza
que el borde físico esté encerrado por ambos rayos: el umbral del residuo,
la oclusión y el ruido pueden desplazar esa transición. Las incertidumbres
angulares reportadas describen solo la discretización de los rayos usados.
"""

import math
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

# Ángulos locales al LiDAR (0° frente, 90° izquierda, 270° derecha).
REGIONES = {"izquierda": (25.0, 85.0), "derecha": (275.0, 335.0)}
REGIONES_CALIBRACION = {"izquierda": (70.0, 110.0),
                       "derecha": (250.0, 290.0)}
RANGO_PARED_REFERENCIA = (0.25, 0.65)  # Solo calibración del escenario
DISTANCIA_INICIAL_PARED = 0.40         # Suplencia inicial si no hay pared
DELTA_MIN = 0.20                       # m, anomalía hacia mayor distancia
TOL_COMPATIBLE = 0.12                  # m, residuo absoluto de pared
MARGEN_ALCANCE = 0.10                  # m, alcance sin extrapolación
MIN_RAYOS = 5
CONFIRMACIONES = 3
MIN_RAYOS_ESTIMACION = 2               # Estimación preliminar, no confirmación
MAX_SEPARACION_BRACKET = 3             # Índices, para tolerar rayos ambiguos
VENTANA_MEDIANA = 5                    # Anchos confirmados, no posiciones locales
INTERVALO_RESUMEN = 1.5                # s (reloj del sistema para logs)

ANOMALIA = "anomalia"
COMPATIBLE = "compatible"
INDETERMINADO = "indeterminado"


@dataclass
class EstimacionBorde:
    angulo_1: float                     # grados, primer extremo del intervalo
    angulo_2: float                     # grados, segundo extremo
    angulo_medio: float                 # grados, dirección elegida
    semiintervalo: float                # grados, SOLO dispersión angular del par
    distancia_a_borde: float            # m, desde LiDAR hacia +X
    ancho_estimado: float               # m, entre borde y pared frontal
    ancho_intervalo: tuple             # m, propagación SOLO angular del par


@dataclass
class EstadoLado:
    distancia_pared: float = DISTANCIA_INICIAL_PARED
    contador: int = 0
    abierto: bool = False
    angulo_inicio: Optional[float] = None
    anomalias: int = 0
    mayor_racha: int = 0
    rayos_evaluados: int = 0
    estimacion: Optional[EstimacionBorde] = None
    anchos_confirmados: deque = field(default_factory=lambda: deque(maxlen=VENTANA_MEDIANA))


def mediana(valores):
    orden = sorted(valores)
    n = len(orden)
    if n == 0:
        return None
    return orden[n // 2] if n % 2 else (orden[n // 2 - 1] + orden[n // 2]) / 2


def angulo_grados(scan, indice):
    return math.degrees(scan.angle_min + indice * scan.angle_increment) % 360.0


def pares_en_angulo(scan, a, b):
    """(ángulo en grados, rango en m), por orden angular del LiDAR."""
    resultado = []
    for i, r in enumerate(scan.ranges):
        deg = angulo_grados(scan, i)
        if a <= deg <= b:
            resultado.append((deg, float(r)))
    return resultado


def estimar_pared(scan, lado, previo):
    inicio, fin = REGIONES_CALIBRACION[lado]
    candidatos = []
    for deg, r in pares_en_angulo(scan, inicio, fin):
        if math.isfinite(r) and scan.range_min <= r <= scan.range_max:
            d = r * abs(math.sin(math.radians(deg)))
            if RANGO_PARED_REFERENCIA[0] <= d <= RANGO_PARED_REFERENCIA[1]:
                candidatos.append(d)
    # Mantener referencia si no quedan suficientes rayos de pared.
    return mediana(candidatos) if len(candidatos) >= 6 else previo


def lectura_frontal(scan):
    """Mediana de rangos finitos dentro de ±3° del frente local."""
    valores = []
    for i, r in enumerate(scan.ranges):
        deg = angulo_grados(scan, i)
        if deg <= 3.0 or deg >= 357.0:
            if math.isfinite(r) and scan.range_min <= r <= scan.range_max:
                valores.append(float(r))
    return mediana(valores)


def clasificar_rayo(scan, deg, r, d_pared):
    seno = abs(math.sin(math.radians(deg)))
    if seno < 1e-6:
        return INDETERMINADO, False
    r_esperado = d_pared / seno
    if not (scan.range_min < r_esperado < scan.range_max - MARGEN_ALCANCE):
        return INDETERMINADO, False
    if math.isinf(r) and r > 0:
        return ANOMALIA, True
    if not (math.isfinite(r) and scan.range_min <= r <= scan.range_max):
        return INDETERMINADO, True
    residuo = r - r_esperado
    if residuo > DELTA_MIN:
        return ANOMALIA, True
    if abs(residuo) <= TOL_COMPATIBLE:
        return COMPATIBLE, True
    return INDETERMINADO, True


def racha_maxima(tipos):
    """Índices inclusivos de la racha mayor de anomalías, o None."""
    mejor = None
    desde = None
    for i, tipo in enumerate(list(tipos) + [INDETERMINADO]):
        if tipo == ANOMALIA and desde is None:
            desde = i
        elif tipo != ANOMALIA and desde is not None:
            fin = i - 1
            if mejor is None or fin - desde + 1 > mejor[1] - mejor[0] + 1:
                mejor = (desde, fin)
            desde = None
    return mejor


def estimar_borde(lecturas, tipos, indices_racha, lado, distancia_pared, frente):
    """Estima el borde desde la frontera de clasificación cercana a 90°.

    Izquierda: anomalías en el lado de ángulos pequeños; buscamos el primer
    rayo COMPATIBLE DESPUÉS de la racha. Derecha: espejo angular, buscamos
    el último COMPATIBLE ANTES de la racha. Si faltan, no inventamos borde.
    """
    if indices_racha is None or frente is None:
        return None
    a, b = indices_racha
    if b - a + 1 < MIN_RAYOS_ESTIMACION:
        return None

    if lado == 'izquierda':
        indice_anomalo = b
        candidatos = range(b + 1, min(len(tipos), b + MAX_SEPARACION_BRACKET + 1))
        indice_pared = next((j for j in candidatos if tipos[j] == COMPATIBLE), None)
    else:
        indice_anomalo = a
        candidatos = range(a - 1, max(-1, a - MAX_SEPARACION_BRACKET - 1), -1)
        indice_pared = next((j for j in candidatos if tipos[j] == COMPATIBLE), None)

    if indice_pared is None:
        return None
    i1, i2 = sorted((indice_anomalo, indice_pared))
    ang1, ang2 = lecturas[i1][0], lecturas[i2][0]
    ang_medio = (ang1 + ang2) / 2

    def dx(angulo_deg):
        tangente = math.tan(math.radians(angulo_deg))
        return distancia_pared / abs(tangente) if abs(tangente) > 1e-9 else math.inf

    dx_1, dx_2, dx_med = dx(ang1), dx(ang2), dx(ang_medio)
    if not all(math.isfinite(v) for v in (dx_1, dx_2, dx_med)):
        return None
    ancho = frente - dx_med
    limites_ancho = (frente - max(dx_1, dx_2), frente - min(dx_1, dx_2))
    if ancho <= 0 or limites_ancho[1] <= 0:
        return None

    return EstimacionBorde(
        angulo_1=ang1, angulo_2=ang2, angulo_medio=ang_medio,
        semiintervalo=(ang2 - ang1)/2,
        distancia_a_borde=dx_med, ancho_estimado=ancho,
        ancho_intervalo=limites_ancho,
    )


def analizar_lado(scan, lado, estado, frente=None):
    estado.distancia_pared = estimar_pared(scan, lado, estado.distancia_pared)
    inicio, fin = REGIONES[lado]
    lecturas = pares_en_angulo(scan, inicio, fin)
    clasificaciones = [clasificar_rayo(scan, deg, r, estado.distancia_pared)
                       for deg, r in lecturas]
    tipos = [par[0] for par in clasificaciones]
    estado.rayos_evaluados = sum(valido for _, valido in clasificaciones)
    estado.anomalias = sum(t == ANOMALIA for t in tipos)
    mejor = racha_maxima(tipos)
    estado.mayor_racha = mejor[1] - mejor[0] + 1 if mejor else 0
    estado.angulo_inicio = lecturas[mejor[0]][0] if mejor else None
    estado.contador = (estado.contador + 1 if estado.mayor_racha >= MIN_RAYOS else 0)
    estado.abierto = estado.contador >= CONFIRMACIONES

    estado.estimacion = estimar_borde(
        lecturas, tipos, mejor, lado, estado.distancia_pared, frente
    )
    if estado.abierto and estado.estimacion is not None:
        # El ancho es invariante ante avance longitudinal en un mismo pasillo
        # ideal; NO mediamos angulos o posiciones relativas al LiDAR en marcha.
        estado.anchos_confirmados.append(estado.estimacion.ancho_estimado)
    elif not estado.abierto:
        estado.anchos_confirmados.clear()


def formatear_lado(lado, estado):
    etiqueta = 'CANDIDATA CONFIRMADA' if estado.abierto else 'sin apertura confirmada'
    comienzo = f'{estado.angulo_inicio:.1f}°' if estado.angulo_inicio is not None else '—'
    base = (f'{lado}: d_pared≈{estado.distancia_pared:.2f} m, '
            f'anomalías={estado.anomalias}/{estado.rayos_evaluados}, '
            f'racha={estado.mayor_racha}, inicio_sector={comienzo}, {etiqueta}')
    est = estado.estimacion
    if est is None:
        return base + ' | borde=NO ESTIMABLE'
    med = mediana(estado.anchos_confirmados)
    resumen = (f' | borde_clasif≈{est.angulo_medio:.2f}° '
               f'[{est.angulo_1:.2f}°, {est.angulo_2:.2f}°] '
               f'(±{est.semiintervalo:.2f}° solo discreto), '
               f'dx_L≈{est.distancia_a_borde:.3f} m, '
               f'M≈{est.ancho_estimado:.3f} m '
               f'[M_angular:{est.ancho_intervalo[0]:.3f},'
               f'{est.ancho_intervalo[1]:.3f}]')
    if med is not None:
        resumen += f', mediana_M≈{med:.3f} m (n={len(estado.anchos_confirmados)})'
    if not estado.abierto:
        resumen += ' (ESTIMACIÓN PRELIMINAR)'
    return base + resumen


class DetectorAperturas(Node):
    def __init__(self):
        super().__init__('detector_aperturas_fase2')
        self.estados = {'izquierda': EstadoLado(), 'derecha': EstadoLado()}
        self.ultimo_resumen = 0.0
        self.primera_lectura = False
        self.estado_anterior = (False, False)
        self.create_subscription(LaserScan, '/scan', self.recibir_scan,
                                 qos_profile_sensor_data)
        self.get_logger().info(
            'Detector PASIVO v2 listo: solo /scan; NO publica /cmd_vel. '
            'Sectores izq. 25–85°, der. 275–335°. '
            'Borde por punto medio de transición (SOLO estimación geométrica).'
        )

    def recibir_scan(self, scan):
        if not scan.ranges or not math.isfinite(scan.angle_increment) or scan.angle_increment <= 0:
            return
        if not math.isfinite(scan.range_max) or scan.range_max <= scan.range_min:
            return
        frente = lectura_frontal(scan)
        for lado, estado in self.estados.items():
            analizar_lado(scan, lado, estado, frente)
        combinado = (self.estados['izquierda'].abierto,
                     self.estados['derecha'].abierto)
        ahora = time.monotonic()
        cambio = combinado != self.estado_anterior
        if cambio or not self.primera_lectura or ahora - self.ultimo_resumen >= INTERVALO_RESUMEN:
            txt_frente = f'{frente:.2f} m' if frente is not None else 'sin lectura finita'
            self.get_logger().info(
                f'Frente={txt_frente} | '
                + formatear_lado('izquierda', self.estados['izquierda'])
                + ' | ' + formatear_lado('derecha', self.estados['derecha'])
            )
            self.ultimo_resumen = ahora
            self.primera_lectura = True
            self.estado_anterior = combinado


def main(args=None):
    rclpy.init(args=args)
    nodo = DetectorAperturas()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
