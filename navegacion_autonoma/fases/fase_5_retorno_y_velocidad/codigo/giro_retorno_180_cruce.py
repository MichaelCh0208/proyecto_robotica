#!/usr/bin/env python3
"""Fase 5.1: recorrido al fondo de un ramal y giro de retorno 180 grados.

Primera prueba de retroceso: NO vuelve al cruce todavía.
Reutiliza el controlador 4.6.1 sin modificarlo y exige reposo ante la pared.
El giro de 180° se mide acumulando incrementos de yaw (robusto al salto +/-pi).
Solo --mover autoriza publicar /cmd_vel.
"""
import argparse
import math
import time

import rclpy

from ensayo_velocidad_cruce_cuatro_direcciones import NavegacionCompletaCruce
from aproximacion_cruce_cuatro_direcciones import xy, wrap, obstaculo_cercano
from soporte_integracion.geometria_cruce import yaw_odom
from giro_cruce_cuatro_direcciones import MAX_EDAD

MIN_DIST_GIRO = 0.30          # distancia LiDAR mínima de cualquier obstáculo
MAX_DESPLAZAMIENTO = 0.045   # 4.5 cm durante la maniobra
MAX_DURACION_GIRO = 23.0     # s (aprox. 11-17 s previstos)
MAX_ANGULO = math.radians(195)
TOL_ANGULO = math.radians(1.0)
TOL_FINAL = math.radians(5.0)
TOL_REPOSO_V = 0.005
TOL_REPOSO_W = 0.020
BARRIDOS_PREVIOS = 5
REPOSO_PREVIO = 0.8
REPOSO_POSTERIOR = 0.8


class GiroRetorno180(NavegacionCompletaCruce):
    def __init__(self, mover, direccion, velocidad_recta, sentido):
        super().__init__(mover=mover, direccion=direccion)
        self.velocidad_recta = velocidad_recta
        self.sentido_180 = +1 if sentido == 'izquierda' else -1
        self.sentido_etiqueta = sentido
        self.t_inicio_confirmacion = None
        self.ultimo_scan_confirmacion = -1
        self.contador_confirmacion = 0
        self.inicio_xy_180 = None
        self.inicio_yaw_180 = None
        self.ultimo_yaw_180 = None
        self.acumulado_180 = 0.0
        self.t_inicio_180 = None
        self.t_parada_180 = None
        self.get_logger().info(
            f'FASE 5.1: direccion={direccion}; velocidad recta={velocidad_recta:.3f}; '
            f'giro 180 hacia {sentido}; SIN regreso posterior al cruce')

    def terminar(self, msg):
        # El controlador de la fase 4.6 invoca terminar() DESPUÉS de haber
        # confirmado la parada física delante de la pared terminal.
        if self.estado == 'PARADA_FINAL_CRUCE':
            self.publicar(0.0, 0.0)
            self.t_inicio_confirmacion = time.monotonic()
            self.ultimo_scan_confirmacion = self.scan_id
            self.contador_confirmacion = 0
            self.set_estado('COMPROBAR_RETORNO_180',
                            'Pared terminal alcanzada; inmovilizado; comprobando espacio LiDAR')
            return
        return super().terminar(msg)

    def validar_giro(self):
        now = time.monotonic()
        if (self.scan is None or self.odom is None or
                self.last_scan is None or self.last_odom is None):
            self.fallar('LiDAR u odometria ausentes durante giro 180'); return False
        if now - self.last_scan > MAX_EDAD or now - self.last_odom > MAX_EDAD:
            self.fallar('LiDAR u odometria obsoletos durante giro 180'); return False
        if self.publicador_externo():
            self.fallar('Otro publicador activo en /cmd_vel'); return False
        minimo = obstaculo_cercano(self.scan)
        if minimo is None or minimo < MIN_DIST_GIRO:
            self.fallar(f'Espacio insuficiente para giro 180: minimo={minimo}'); return False
        if self.inicio_xy_180 is not None:
            deriva = math.dist(xy(self.odom), self.inicio_xy_180)
            if deriva > MAX_DESPLAZAMIENTO:
                self.fallar(f'Traslacion involuntaria durante giro 180: {deriva:.3f} m')
                return False
        return True

    def control(self):
        estados = ('COMPROBAR_RETORNO_180', 'GIRANDO_180', 'PARADA_POST_180')
        if self.estado not in estados:
            return super().control()
        self.publicar(0.0, 0.0)
        if self.terminado:
            return
        if not self.validar_giro():
            return
        now = time.monotonic()
        if self.estado == 'COMPROBAR_RETORNO_180':
            if now - self.t_inicio_confirmacion > 12.0:
                self.fallar('No se confirmo espacio/referencias suficientes para giro 180')
                return
            tw = self.odom.twist.twist
            if abs(tw.linear.x) > TOL_REPOSO_V or abs(tw.angular.z) > TOL_REPOSO_W:
                self.contador_confirmacion = 0
                return
            if self.scan_id != self.ultimo_scan_confirmacion:
                self.ultimo_scan_confirmacion = self.scan_id
                self.contador_confirmacion += 1
            if now - self.t_inicio_confirmacion < REPOSO_PREVIO or self.contador_confirmacion < BARRIDOS_PREVIOS:
                return
            self.inicio_xy_180 = xy(self.odom)
            self.inicio_yaw_180 = yaw_odom(self.odom)
            self.ultimo_yaw_180 = self.inicio_yaw_180
            self.acumulado_180 = 0.0
            self.t_inicio_180 = now
            self.set_estado('GIRANDO_180',
                            f'Giro de retorno {self.sentido_etiqueta}, v=0, objetivo=180 grados')
            return
        if self.estado == 'GIRANDO_180':
            if now - self.t_inicio_180 > MAX_DURACION_GIRO:
                self.fallar('Tiempo maximo de giro 180 excedido'); return
            yaw_actual = yaw_odom(self.odom)
            delta = wrap(yaw_actual - self.ultimo_yaw_180)
            # Se suman incrementos sucesivos, sin calcular wrap(yaw - yaw_inicial)
            # ya que eso falla justo en +/-180 grados.
            if abs(delta) > math.radians(30):
                self.fallar('Salto odometrico angular no interpretable'); return
            self.acumulado_180 += delta
            self.ultimo_yaw_180 = yaw_actual
            progreso = self.sentido_180 * self.acumulado_180
            if progreso < math.radians(-4) or progreso > MAX_ANGULO:
                self.fallar('Sentido incorrecto o exceso de giro 180'); return
            pendiente = math.pi - progreso
            if pendiente <= TOL_ANGULO:
                self.publicar(0.0, 0.0)
                self.t_parada_180 = now
                self.set_estado('PARADA_POST_180',
                                f'Rotacion acumulada={math.degrees(self.acumulado_180):+.3f} grados')
                return
            omega = .30 if pendiente > math.radians(20) else .10
            self.publicar(0.0, self.sentido_180 * omega)
            self.registrar(f'GIRANDO_180 {self.sentido_etiqueta}; '
                           f'progreso={math.degrees(progreso):.2f}; '
                           f'faltante={math.degrees(pendiente):.2f}')
            return
        if self.estado == 'PARADA_POST_180':
            if now - self.t_parada_180 < REPOSO_POSTERIOR:
                return
            tw = self.odom.twist.twist
            if abs(tw.linear.x) > TOL_REPOSO_V or abs(tw.angular.z) > TOL_REPOSO_W:
                self.fallar('Robot no quedo inmovil tras el giro 180'); return
            angular = abs(wrap(yaw_odom(self.odom) - (self.inicio_yaw_180 + math.pi)))
            if angular > TOL_FINAL:
                self.fallar(f'Error angular final excesivo: {math.degrees(angular):.2f} grados')
                return
            deriva = math.dist(xy(self.odom), self.inicio_xy_180)
            self.terminar(f'Fase 5.1 completada: giro {self.sentido_etiqueta} '
                         f'{math.degrees(self.acumulado_180):+.3f} grados; '
                         f'error final={math.degrees(angular):.3f} grados; '
                         f'desplazamiento={deriva:.3f} m; SIN retroceso lineal')


def main():
    p = argparse.ArgumentParser(description='Fase 5.1: cruce + hasta pared final y giro de retorno 180')
    a = p.add_mutually_exclusive_group()
    a.add_argument('--mover', action='store_true', help='Autorizar movimiento Gazebo')
    a.add_argument('--diagnostico', action='store_true', help='No publicar movimiento (por defecto)')
    p.add_argument('--direccion', choices=['izquierda', 'derecha', 'frente'], required=True,
                   help='Ramal que se recorre antes del giro de retorno')
    p.add_argument('--sentido-retorno', choices=['izquierda', 'derecha'], default='izquierda')
    p.add_argument('--velocidad-recta', type=float, choices=(0.04, 0.06), default=0.06)
    args = p.parse_args()
    rclpy.init()
    nodo = GiroRetorno180(args.mover, args.direccion,
                         args.velocidad_recta, args.sentido_retorno)
    try:
        while rclpy.ok() and not nodo.terminado:
            rclpy.spin_once(nodo, timeout_sec=0.1)
    except KeyboardInterrupt:
        nodo.get_logger().warning('Ensayo interrumpido: detencion inmediata solicitada')
    finally:
        nodo.cerrar()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
