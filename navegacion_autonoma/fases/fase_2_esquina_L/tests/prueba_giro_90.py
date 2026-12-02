#!/usr/bin/env python3
"""FASE 2.4 — Ensayo aislado de giro de ±90° en TurtleBot3 (ROS 2 Jazzy).

Propósito: medir un giro sobre el propio centro en una zona DESPEJADA.
Este nodo NO detecta obstáculos ni autoriza giros dentro de una esquina en L.
No ejecutar junto con otro publicador activo de /cmd_vel.

Modelo cinemático ideal:
    x_punto = v cos(theta), y_punto = v sin(theta), theta_punto = omega.
    Durante el experimento v = 0 y theta_obj = theta_inicial ± pi/2.

Control por etapas (error dirigido restante, en radianes):
    si error > 10°: omega = ±0.30 rad/s
    si 1° < error <= 10°: omega = ±0.10 rad/s
    si error <= 1°: omega = 0 (sin correcciones inversas en este primer ensayo).

Registro: CSV con la orientación, error, comando y desplazamiento odométrico.
La orientación y el desplazamiento derivan de /odom; no son verdad-terreno.
"""

import argparse
import csv
import math
import time
from datetime import datetime
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


# Parámetros iniciales acordados para el primer experimento (NO calibrados aún).
OMEGA_ALTA = 0.30                      # rad/s
OMEGA_BAJA = 0.10                      # rad/s
UMBRAL_BAJA = math.radians(10.0)      # rad; quedan 10 grados
TOLERANCIA = math.radians(1.0)        # rad; parada dentro de ±1 grado
GIRO_OBJETIVO = math.pi / 2.0         # rad = 90 grados
PERIODO_CONTROL = 0.05                # s; control a 20 Hz
MAX_EDAD_ODOM = 0.70                  # s; detener si /odom deja de actualizarse
MAX_ESPERA_INICIAL = 10.0             # s; no arrancar sin odometría
MAX_TIEMPO_GIRO = 15.0                # s; tiempo máximo desde el inicio de la rotación
MAX_GIRO_ACEPTABLE = math.radians(105.0)  # rad; límite de seguridad del ensayo
TIEMPO_ASENTAMIENTO = 0.80           # s; enviar ceros y observar giro residual


def envolver_angulo(angulo):
    """Normaliza a [-pi, pi); permite comparar yaw antes/después de cruzar ±pi."""
    return (angulo + math.pi) % (2.0 * math.pi) - math.pi


def yaw_desde_cuaternion(q):
    """Extrae yaw (rotación alrededor de Z) del cuaternión de /odom."""
    numerador = 2.0 * (q.w * q.z + q.x * q.y)
    denominador = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(numerador, denominador)


class PruebaGiro90(Node):
    def __init__(self, direccion, tipo_cmd):
        super().__init__("prueba_giro_90")
        self.direccion = direccion
        self.signo = 1.0 if direccion == "izquierda" else -1.0
        self.tipo_cmd = tipo_cmd

        # Adaptación al entorno: la Fase 1 usó Twist; algunas instalaciones
        # de TurtleBot3 Jazzy consumen TwistStamped (ver tipo real de /cmd_vel).
        self.publicador = self.create_publisher(
            Twist if tipo_cmd == "twist" else TwistStamped, "/cmd_vel", 10
        )
        self.create_subscription(Odometry, "/odom", self.recibir_odom, 10)
        self.create_timer(PERIODO_CONTROL, self.controlar)

        self.odom = None
        self.ultima_odom = None
        self.inicio_espera = time.monotonic()
        self.t_inicio = None
        self.yaw_inicial = None
        self.x_inicial = None
        self.y_inicial = None
        self.t_parada = None
        self.motivo = ""
        self.finalizado = False
        self.ultima_omega = 0.0
        self.etapa = "esperando_odometria"

        # Guardar una tabla para realizar las gráficas y análisis posteriormente.
        carpeta = Path(__file__).resolve().parent / "resultados_fase2"
        carpeta.mkdir(parents=True, exist_ok=True)
        fecha = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.ruta_csv = carpeta / f"giro_{direccion}_{fecha}.csv"
        self.archivo_csv = self.ruta_csv.open("w", newline="", encoding="utf-8")
        self.registro = csv.writer(self.archivo_csv)
        self.registro.writerow([
            "tiempo_s", "direccion", "etapa", "giro_objetivo_deg",
            "giro_medido_deg", "error_restante_deg", "omega_comando_rad_s",
            "omega_odom_rad_s", "desplazamiento_centro_m",
        ])
        self.get_logger().info(
            f"Ensayo preparado: {direccion}, velocidad lineal 0 m/s; "
            f"cmd_vel={tipo_cmd}. Registro: {self.ruta_csv}"
        )

    def recibir_odom(self, mensaje):
        q = mensaje.pose.pose.orientation
        valores = (q.x, q.y, q.z, q.w,
                   mensaje.pose.pose.position.x, mensaje.pose.pose.position.y)
        if not all(math.isfinite(a) for a in valores):
            self.detener("Odometría con valores no finitos")
            return
        self.odom = mensaje
        self.ultima_odom = time.monotonic()

    def publicar_velocidad(self, omega):
        """Siempre ordena v=0: este script ensaya exclusivamente la rotación."""
        if self.tipo_cmd == "twist":
            mensaje = Twist()
            mensaje.linear.x = 0.0
            mensaje.angular.z = float(omega)
        else:
            mensaje = TwistStamped()
            mensaje.header.stamp = self.get_clock().now().to_msg()
            mensaje.header.frame_id = "base_link"
            mensaje.twist.linear.x = 0.0
            mensaje.twist.angular.z = float(omega)
        self.publicador.publish(mensaje)
        self.ultima_omega = omega

    def datos_actuales(self):
        """Devuelve avance angular relativo, error firmado y desplazamiento del centro."""
        if self.odom is None or self.yaw_inicial is None:
            return None
        yaw_actual = yaw_desde_cuaternion(self.odom.pose.pose.orientation)
        giro_medido = envolver_angulo(yaw_actual - self.yaw_inicial)
        error = self.signo * GIRO_OBJETIVO - giro_medido
        x = self.odom.pose.pose.position.x - self.x_inicial
        y = self.odom.pose.pose.position.y - self.y_inicial
        desplazamiento = math.hypot(x, y)
        return giro_medido, error, desplazamiento

    def escribir_fila(self, ahora):
        datos = self.datos_actuales()
        if datos is None:
            return
        giro, error, desplazamiento = datos
        t = 0.0 if self.t_inicio is None else ahora - self.t_inicio
        self.registro.writerow([
            f"{t:.4f}", self.direccion, self.etapa,
            f"{self.signo * 90.0:.4f}", f"{math.degrees(giro):.4f}",
            f"{math.degrees(error):.4f}", f"{self.ultima_omega:.4f}",
            f"{self.odom.twist.twist.angular.z:.4f}", f"{desplazamiento:.5f}",
        ])
        self.archivo_csv.flush()

    def detener(self, motivo):
        """Cambia a asentamiento: publica ceros y sigue midiendo 0.8 s."""
        if self.t_parada is None:
            self.motivo = motivo
            self.t_parada = time.monotonic()
            self.etapa = "asentamiento"
            self.get_logger().info(f"Orden de parada: {motivo}")
        self.publicar_velocidad(0.0)

    def controlar(self):
        ahora = time.monotonic()
        if self.finalizado:
            return

        if self.t_parada is not None:
            self.publicar_velocidad(0.0)
            self.escribir_fila(ahora)
            if ahora - self.t_parada >= TIEMPO_ASENTAMIENTO:
                self.finalizado = True
                self.etapa = "finalizado"
                datos = self.datos_actuales()
                if datos is not None:
                    giro, error, desplazamiento = datos
                    self.get_logger().info(
                        f"RESULTADO: giro={math.degrees(giro):+.3f}°, "
                        f"error_final={math.degrees(error):+.3f}°, "
                        f"desplazamiento_centro_odom={desplazamiento:.4f} m; "
                        f"motivo={self.motivo}"
                    )
                self.get_logger().info(f"CSV guardado: {self.ruta_csv}")
            return

        if self.odom is None:
            self.publicar_velocidad(0.0)
            if ahora - self.inicio_espera > MAX_ESPERA_INICIAL:
                self.detener("No se recibió /odom dentro del plazo")
            return

        if self.ultima_odom is None or ahora - self.ultima_odom > MAX_EDAD_ODOM:
            self.detener("Odometría desactualizada")
            return

        if self.t_inicio is None:
            # Al comenzar cada ensayo, tomar la orientación y posición actuales.
            self.yaw_inicial = yaw_desde_cuaternion(self.odom.pose.pose.orientation)
            self.x_inicial = self.odom.pose.pose.position.x
            self.y_inicial = self.odom.pose.pose.position.y
            self.t_inicio = ahora
            self.get_logger().info(
                f"Inicio: yaw={math.degrees(self.yaw_inicial):+.2f}°, "
                f"objetivo_relativo={self.signo * 90:+.0f}°"
            )

        datos = self.datos_actuales()
        giro, error, _desplazamiento = datos
        restante_en_sentido_giro = self.signo * error
        progreso_en_sentido_giro = self.signo * giro

        if ahora - self.t_inicio > MAX_TIEMPO_GIRO:
            self.detener("Tiempo máximo de giro excedido")
        elif progreso_en_sentido_giro > MAX_GIRO_ACEPTABLE:
            self.detener("Se superaron los 105° de rotación")
        elif restante_en_sentido_giro <= TOLERANCIA:
            # Detener al entrar en ±1°; si se sobrepasa, NO invertir el giro.
            self.detener("Se alcanzó el umbral de parada (±1°)")
        elif restante_en_sentido_giro <= UMBRAL_BAJA:
            self.etapa = "velocidad_baja"
            self.publicar_velocidad(self.signo * OMEGA_BAJA)
        else:
            self.etapa = "velocidad_alta"
            self.publicar_velocidad(self.signo * OMEGA_ALTA)

        self.escribir_fila(ahora)

    def cerrar(self):
        self.publicar_velocidad(0.0)
        self.archivo_csv.flush()
        self.archivo_csv.close()


def main():
    parser = argparse.ArgumentParser(description="Experimento fase 2.4: giro puro de 90 grados")
    parser.add_argument("--direccion", choices=("derecha", "izquierda"), required=True)
    parser.add_argument(
        "--tipo-cmd", choices=("twist", "stamped"), default="twist",
        help="Formato usado en /cmd_vel: twist (Fase 1) o stamped (algunas instalaciones Jazzy)",
    )
    args, extras_ros = parser.parse_known_args()

    rclpy.init(args=extras_ros)
    nodo = PruebaGiro90(args.direccion, args.tipo_cmd)
    try:
        while rclpy.ok() and not nodo.finalizado:
            rclpy.spin_once(nodo, timeout_sec=0.1)
    except KeyboardInterrupt:
        nodo.detener("Interrupción manual")
    finally:
        # Reiteramos velocidad cero para detener incluso ante una interrupción manual.
        for _ in range(10):
            nodo.publicar_velocidad(0.0)
            time.sleep(0.05)
        nodo.cerrar()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
