#!/usr/bin/env python3
"""Fase 4.3: aproximación al centro de un cruce + y giro en el sitio.

Reutiliza sin modificar la máquina de estados validada en fase 4.2.
--hasta centro: solo aproximación; --hasta giro: giro opcional a izquierda/derecha.
--direccion frente: se detiene en el centro y mantiene el rumbo, SIN avanzar.
Por defecto es pasivo. Solo --mover publica TwistStamped en /cmd_vel.
"""
import argparse
import math
import time
from pathlib import Path

import rclpy
from aproximacion_cruce_cuatro_direcciones import (
    AproximacionCruce, MAX_EDAD, MAX_TIEMPO, REPOSO,
    MAX_DESVIO_LATERAL, obstaculo_cercano, xy, proyectar, lateral, wrap,
)
from soporte_integracion.geometria_cruce import yaw_odom

# Conservadores como en fase 3.3 T; sin avance lineal durante el giro.
MIN_LIBRE_GIRO = 0.30
MAX_CAMBIO_POS_GIRO = 0.045
MAX_TIEMPO_GIRO = 15.0
TOL_REPOSO_V = 0.005
TOL_REPOSO_W = 0.020
CONFIRMAR_BARRIDOS = 5
TOL_ANGULO = math.radians(1.0)
TOL_ANGULO_POST = math.radians(5.0)
MAX_GIRO_SEGURO = math.radians(105.0)


class GiroCruce(AproximacionCruce):
    def __init__(self, mover, hasta, direccion):
        super().__init__(mover)
        self.hasta = hasta
        self.direccion = direccion
        self.sentido = 1 if direccion == 'izquierda' else -1
        self.giro_racha = 0
        self.giro_scan_id = -1
        self.scan_id = 0
        self.yaw_giro_inicial = None
        self.xy_giro_inicial = None
        self.t_inicio_giro = None
        self.t_reposo_giro = None
        # El nombre del nodo se conserva, para respetar la verificación
        # de un único publicador /cmd_vel heredada de la fase 4.2.
        self.get_logger().info(
            f'FASE 4.3: hasta={hasta}; direccion={direccion}; '
            'NO avance posterior al giro; v=0 durante rotacion')

    def on_scan(self, scan):
        super().on_scan(scan)
        if scan.ranges and scan.angle_increment > 0:
            self.scan_id += 1

    def verificar_datos_giro(self):
        now=time.monotonic()
        if now-self.t0>MAX_TIEMPO:
            self.fallar('Tiempo máximo de ensayo excedido'); return False
        if self.odom is None or self.scan is None:
            self.fallar('Faltan datos LiDAR u odometría'); return False
        if now-self.last_odom>MAX_EDAD or now-self.last_scan>MAX_EDAD:
            self.fallar('LiDAR u odometría obsoletos'); return False
        if self.publicador_externo():
            self.fallar('Otro publicador /cmd_vel activo'); return False
        minimo=obstaculo_cercano(self.scan)
        # Sin retorno dentro del rango es válido como dato abierto en algunos
        # sectores, pero no constituye autorización: el espacio para girar
        # exige lecturas finitas cercanas suficientes.
        if minimo is None or minimo < MIN_LIBRE_GIRO:
            self.fallar('No se confirmó reserva LiDAR mínima para el giro'); return False
        if self.objetivo is None or self.yaw_ref is None or self.inicio_lateral is None:
            self.fallar('Objetivo del cruce no inicializado'); return False
        return True

    def verificar_pose(self):
        p=xy(self.odom)
        resto=self.objetivo-proyectar(p,self.yaw_ref)
        desvio=self.inicio_lateral-lateral(p,self.yaw_ref)
        if abs(resto)>.045 or abs(desvio)>MAX_DESVIO_LATERAL:
            self.fallar('Pose del centro no apta para giro'); return False
        if abs(wrap(yaw_odom(self.odom)-self.yaw_ref))>math.radians(8):
            self.fallar('Orientación previa al giro fuera de tolerancia'); return False
        return True

    def control(self):
        if self.terminado:
            self.publicar(); return
        now=time.monotonic()
        # Dejar intacto el controlador de fase 4.2 hasta alcanzar PARADA_CENTRO.
        if self.estado not in ('PARADA_CENTRO','COMPROBAR_GIRO','GIRANDO','PARADA_POST_GIRO'):
            return super().control()
        self.publicar()
        if not self.verificar_datos_giro():return
        if self.estado == 'PARADA_CENTRO':
            if now-self.t_parada < REPOSO:return
            if not self.verificar_pose():return
            tw=self.odom.twist.twist
            if abs(tw.linear.x)>TOL_REPOSO_V or abs(tw.angular.z)>TOL_REPOSO_W:
                self.fallar('Robot no quedó en reposo en el centro');return
            if self.hasta=='centro' or self.direccion=='frente':
                self.terminar('Centro alcanzado; dirección frente sin giro ni avance posterior.')
                return
            self.giro_scan_id=self.scan_id
            self.giro_racha=0
            self.set_estado('COMPROBAR_GIRO',f'Giro {self.direccion} solicitado; v=0')
            return
        if self.estado=='COMPROBAR_GIRO':
            if not self.verificar_pose():return
            tw=self.odom.twist.twist
            if abs(tw.linear.x)>TOL_REPOSO_V or abs(tw.angular.z)>TOL_REPOSO_W:
                self.fallar('Robot no permanece quieto antes del giro');return
            if self.scan_id!=self.giro_scan_id:
                self.giro_scan_id=self.scan_id
                self.giro_racha+=1
            if self.giro_racha>=CONFIRMAR_BARRIDOS:
                self.yaw_giro_inicial=yaw_odom(self.odom)
                self.xy_giro_inicial=xy(self.odom)
                self.t_inicio_giro=now
                self.set_estado('GIRANDO',f'{self.direccion} 90 grados; sin avance')
            return
        if self.estado=='GIRANDO':
            if now-self.t_inicio_giro>MAX_TIEMPO_GIRO:
                self.fallar('Tiempo máximo de giro excedido');return
            if math.dist(xy(self.odom),self.xy_giro_inicial)>MAX_CAMBIO_POS_GIRO:
                self.fallar('Traslación involuntaria durante el giro');return
            progreso=self.sentido*wrap(yaw_odom(self.odom)-self.yaw_giro_inicial)
            if progreso<math.radians(-3) or progreso>MAX_GIRO_SEGURO:
                self.fallar('Sentido incorrecto o exceso de giro');return
            faltante=math.pi/2-progreso
            if faltante<=TOL_ANGULO:
                self.publicar(0,0)
                self.t_reposo_giro=now
                self.set_estado('PARADA_POST_GIRO',
                    f'Giro odométrico={math.degrees(progreso):.3f}°')
                return
            omega=self.sentido*(.30 if faltante>math.radians(15) else .10)
            self.publicar(0,omega)
            self.registrar('giro_'+self.direccion)
            return
        if self.estado=='PARADA_POST_GIRO':
            if now-self.t_reposo_giro<REPOSO:return
            tw=self.odom.twist.twist
            if abs(tw.linear.x)>TOL_REPOSO_V or abs(tw.angular.z)>TOL_REPOSO_W:
                self.fallar('Robot no quedó en reposo después del giro');return
            if math.dist(xy(self.odom),self.xy_giro_inicial)>MAX_CAMBIO_POS_GIRO:
                self.fallar('Posición cambió durante la parada posterior');return
            progreso=self.sentido*wrap(yaw_odom(self.odom)-self.yaw_giro_inicial)
            if abs(progreso-math.pi/2)>TOL_ANGULO_POST:
                self.fallar('Error angular posterior al giro > 5°');return
            self.terminar(f'Giro {self.direccion} completado: '
                f'{math.degrees(progreso):.3f}° por odometría. SIN avance posterior.')


def main():
    parser=argparse.ArgumentParser(description='Fase 4.3: cruce +, giro sin avanzar')
    g=parser.add_mutually_exclusive_group()
    g.add_argument('--mover',action='store_true',help='Autoriza /cmd_vel TwistStamped')
    g.add_argument('--diagnostico',action='store_true',help='Sin movimiento (por defecto)')
    parser.add_argument('--hasta',choices=['centro','giro'],default='giro')
    parser.add_argument('--direccion',choices=['izquierda','derecha','frente'],default='izquierda')
    args=parser.parse_args()
    rclpy.init()
    node=GiroCruce(args.mover,args.hasta,args.direccion)
    try:
        while rclpy.ok() and not node.terminado:
            rclpy.spin_once(node,timeout_sec=.1)
    except KeyboardInterrupt:
        node.get_logger().warning('Ensayo interrumpido; enviando velocidad cero')
    finally:
        node.cerrar()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
