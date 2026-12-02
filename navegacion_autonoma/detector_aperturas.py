#!/usr/bin/env python3
"""Fase 2.1: observador PASIVO de posibles aperturas laterales (ROS 2 Jazzy).

No publica /cmd_vel y no autoriza ni realiza giros. Separa el sector
posterior (que puede contener +inf por falta de pared) de los sectores
laterales delanteros donde se busca una pared previamente observada.

Modelo local de pared lateral: y = +/-d. Para un rayo en theta:
    r_esperado = d / abs(sin(theta))
Si la lectura es mucho mayor (o +inf con la interseccion predicha dentro
el alcance valido), el rayo deja de ser compatible con esa pared.

Criterio de candidato: >= MIN_RAYOS consecutivos con anomalia y confirmacion
por >= CONFIRMACIONES exploraciones consecutivas. Es solo un detector
exploratorio: no estima aun ancho completo, borde global ni maniobrabilidad.
"""

import math
import time
from dataclasses import dataclass
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


# Ventanas en grados del MARCO LOCAL del LiDAR: 0° frontal, 90° izq.
REGIONES = {
    "izquierda": (25.0, 85.0),
    "derecha": (275.0, 335.0),
}
REGIONES_CALIBRACION = {
    "izquierda": (70.0, 110.0),
    "derecha": (250.0, 290.0),
}
RANGO_PARED_REFERENCIA = (0.25, 0.65)  # m, escenario de pasillo M≈0.80 m
DISTANCIA_INICIAL_PARED = 0.40         # m, geometria nominal del escenario
DELTA_MIN = 0.20                      # m, residuo radial para anomalia
MARGEN_ALCANCE = 0.10                 # m, no extrapolar en el limite de rango
MIN_RAYOS = 5                         # rayos consecutivos anómalos
CONFIRMACIONES = 3                    # scans consecutivos
INTERVALO_RESUMEN = 1.5               # segundos de tiempo de pared


@dataclass
class EstadoLado:
    distancia_pared: float = DISTANCIA_INICIAL_PARED
    contador: int = 0
    abierto: bool = False
    angulo_inicio: Optional[float] = None
    anomalias: int = 0
    mayor_racha: int = 0
    rayos_evaluados: int = 0


def mediana(valores):
    orden = sorted(valores)
    n = len(orden)
    if n == 0:
        return None
    if n % 2:
        return orden[n // 2]
    return 0.5 * (orden[n // 2 - 1] + orden[n // 2])


def angulo_grados(scan, indice):
    return math.degrees(scan.angle_min + indice * scan.angle_increment) % 360.0


def pares_en_angulo(scan, a, b):
    """Devuelve (angulo_deg, lectura) únicamente en ventana sin cruce de 360°."""
    return [
        (angulo_grados(scan, i), float(r))
        for i, r in enumerate(scan.ranges)
        if a <= angulo_grados(scan, i) <= b
    ]


def estimar_pared(scan, lado, previo):
    inicio, fin = REGIONES_CALIBRACION[lado]
    candidatos = []
    for deg, r in pares_en_angulo(scan, inicio, fin):
        if math.isfinite(r) and scan.range_min <= r <= scan.range_max:
            d = r * abs(math.sin(math.radians(deg)))
            if RANGO_PARED_REFERENCIA[0] <= d <= RANGO_PARED_REFERENCIA[1]:
                candidatos.append(d)
    # Si la pared desaparece del sector de calibración, mantenemos el valor
    # anterior, sin confundir una pared distante con la antigua pared lateral.
    if len(candidatos) >= 6:
        return mediana(candidatos)
    return previo


def analizar_lado(scan, lado, estado):
    estado.distancia_pared = estimar_pared(scan, lado, estado.distancia_pared)
    inicio, fin = REGIONES[lado]
    lecturas = pares_en_angulo(scan, inicio, fin)
    flags = []
    evaluados = 0

    for deg, r in lecturas:
        seno = abs(math.sin(math.radians(deg)))
        if seno < 1e-6:
            flags.append(False)
            continue
        predicho = estado.distancia_pared / seno
        # Solo esperamos retorno si la pared hipotética queda dentro de rango.
        if predicho >= scan.range_max - MARGEN_ALCANCE or predicho <= scan.range_min:
            flags.append(False)
            continue
        evaluados += 1
        # +inf solo es significativo cuando la pared esperada debia ser visible.
        # -inf/nan no se consideran evidencia; se tratan como datos inválidos.
        if math.isinf(r) and r > 0:
            diferente = True
        elif math.isfinite(r) and scan.range_min <= r <= scan.range_max:
            diferente = r - predicho > DELTA_MIN
        else:
            diferente = False
        flags.append(diferente)

    racha, maxima, inicio_actual, inicio_max = 0, 0, None, None
    for indice, bandera in enumerate(flags):
        if bandera:
            if racha == 0:
                inicio_actual = lecturas[indice][0]
            racha += 1
            if racha > maxima:
                maxima = racha
                inicio_max = inicio_actual
        else:
            racha = 0

    estado.anomalias = sum(flags)
    estado.mayor_racha = maxima
    estado.rayos_evaluados = evaluados
    estado.angulo_inicio = inicio_max
    estado.contador = estado.contador + 1 if maxima >= MIN_RAYOS else 0
    estado.abierto = estado.contador >= CONFIRMACIONES


def lectura_frontal(scan):
    """Mínimo robusto del frente ±3°, solo lecturas finitas válidas."""
    valores = []
    for i, r in enumerate(scan.ranges):
        deg = angulo_grados(scan, i)
        if (deg <= 3.0 or deg >= 357.0) and math.isfinite(r):
            if scan.range_min <= r <= scan.range_max:
                valores.append(float(r))
    return mediana(valores)


class DetectorAperturas(Node):
    def __init__(self):
        super().__init__('detector_aperturas_fase2')
        self.estados = {
            'izquierda': EstadoLado(),
            'derecha': EstadoLado(),
        }
        self.ultimo_resumen = 0.0
        self.primera_lectura = False
        self.estado_anterior = (False, False)
        self.create_subscription(LaserScan, '/scan', self.recibir_scan, qos_profile_sensor_data)
        self.get_logger().info(
            'Detector PASIVO listo: solo suscrito a /scan; NO publica /cmd_vel. '
            'Sectores: izq. 25–85°, der. 275–335°. '
            'Los rayos posteriores se excluyen de la detección.'
        )

    def recibir_scan(self, scan):
        if not scan.ranges or not math.isfinite(scan.angle_increment) or scan.angle_increment <= 0:
            return
        if not math.isfinite(scan.range_max) or scan.range_max <= scan.range_min:
            return
        for lado, estado in self.estados.items():
            analizar_lado(scan, lado, estado)

        combinado = (
            self.estados['izquierda'].abierto,
            self.estados['derecha'].abierto,
        )
        ahora = time.monotonic()
        cambio = combinado != self.estado_anterior
        if cambio or not self.primera_lectura or ahora - self.ultimo_resumen >= INTERVALO_RESUMEN:
            frente = lectura_frontal(scan)
            valor_frente = f'{frente:.2f} m' if frente is not None else 'sin lectura finita'
            def resumen(lado):
                e = self.estados[lado]
                etiqueta = 'CANDIDATA CONFIRMADA' if e.abierto else 'sin apertura confirmada'
                comienzo = f'{e.angulo_inicio:.1f}°' if e.angulo_inicio is not None else '—'
                return (f'{lado}: d_pared≈{e.distancia_pared:.2f} m, '
                        f'anomalías={e.anomalias}/{e.rayos_evaluados}, '
                        f'racha={e.mayor_racha}, inicio_sector={comienzo}, {etiqueta}')
            self.get_logger().info(
                f'Frente={valor_frente} | '
                + resumen('izquierda') + ' | ' + resumen('derecha')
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
