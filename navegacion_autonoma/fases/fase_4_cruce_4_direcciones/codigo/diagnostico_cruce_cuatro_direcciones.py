#!/usr/bin/env python3
"""Fase 4.1 — diagnóstico PASIVO de intersección +.

NO crea publicador de /cmd_vel, NO controla movimiento, NO depende del
ancho nominal del escenario ni de una pared frontal próxima.
Ejecución: python3 navegacion_autonoma/diagnostico_cruce_cuatro_direcciones.py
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
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from soporte_integracion.geometria_cruce import (
    referencia_lateral,borde_proximo,frontal,proyectar_borde_en_odom,yaw_odom
)

# Parámetros provisionales para ensayos; no representan garantías de precisión.
N_ANCHOS=5
N_CONFIRMACION=5
TOL_BORDES=.08
TOL_ESTABILIDAD=.05
OFFSET_LIDAR_X=-.035    # calibración provisional de fase 1; revisar extrínsecos
PERIODO_LOG=1.0

class DiagnosticoCruce(Node):
    def __init__(self,salida):
        super().__init__('diagnostico_cruce_cuatro_direcciones')
        self.odom=None
        self.t_odom=0.
        self.yaw_ref=None
        self.anchos=deque(maxlen=N_ANCHOS)
        self.ancho_congelado=None
        self.bordes_i=deque(maxlen=N_CONFIRMACION)
        self.bordes_d=deque(maxlen=N_CONFIRMACION)
        self.confirmado=False
        self.racha=0
        self.ultimo_log=0.
        self.ultimo_estado=None
        self.archivo=Path(salida)
        self.archivo.parent.mkdir(exist_ok=True,parents=True)
        self.fh=self.archivo.open('w',newline='',encoding='utf-8')
        cols=['fecha','estado','dist_izq','dist_der','ancho_est','ancho_congelado',
              'borde_izq_odom','borde_der_odom','diferencia_bordes',
              'centro_odom','centro_desde_robot','frente_m','continuidad_frontal',
              'confirmaciones','cruce_confirmado']
        self.csv=csv.DictWriter(self.fh,fieldnames=cols)
        self.csv.writeheader()
        self.create_subscription(LaserScan,'/scan',self.procesar,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/odom',self.recibir_odom,10)
        self.get_logger().info('FASE 4.1: DIAGNOSTICO PASIVO CRUCE +; SIN /cmd_vel; CSV='+str(self.archivo))

    def recibir_odom(self,msg):
        self.odom=msg
        self.t_odom=time.monotonic()
        if self.yaw_ref is None:self.yaw_ref=yaw_odom(msg)

    def procesar(self,scan):
        if self.odom is None or time.monotonic()-self.t_odom>1.0 or not scan.ranges:
            return
        dI=referencia_lateral(scan,'izquierda')
        dD=referencia_lateral(scan,'derecha')
        bi=borde_proximo(scan,'izquierda',dI) if dI is not None else None
        bd=borde_proximo(scan,'derecha',dD) if dD is not None else None
        apertura=bi is not None or bd is not None
        # No actualizar el ancho desde el primer indicio de abertura.
        if apertura and self.ancho_congelado is None and len(self.anchos)>=N_ANCHOS:
            self.ancho_congelado=statistics.median(self.anchos)
        if not apertura and self.ancho_congelado is None and dI is not None and dD is not None:
            candidato=dI+dD
            if .45<candidato<1.20:
                self.anchos.append(candidato)
        M=self.ancho_congelado if self.ancho_congelado is not None else (
            statistics.median(self.anchos) if len(self.anchos)>=N_ANCHOS else None)
        if M is not None and apertura and self.ancho_congelado is None:
            self.ancho_congelado=M
        angerr=math.atan2(math.sin(yaw_odom(self.odom)-self.yaw_ref),math.cos(yaw_odom(self.odom)-self.yaw_ref))
        fiable_odom=abs(angerr)<math.radians(8)
        s_robot=proyectar_borde_en_odom(self.odom,self.yaw_ref,0.)
        sI=proyectar_borde_en_odom(self.odom,self.yaw_ref,OFFSET_LIDAR_X+bi[0]) if bi and fiable_odom else None
        sD=proyectar_borde_en_odom(self.odom,self.yaw_ref,OFFSET_LIDAR_X+bd[0]) if bd and fiable_odom else None
        compatible=sI is not None and sD is not None and abs(sI-sD)<=TOL_BORDES
        if compatible and M is not None:
            self.bordes_i.append(sI)
            self.bordes_d.append(sD)
        else:
            self.bordes_i.clear();self.bordes_d.clear();self.racha=0
        est_i=statistics.median(self.bordes_i) if self.bordes_i else None
        est_d=statistics.median(self.bordes_d) if self.bordes_d else None
        est_b=(est_i+est_d)/2 if est_i is not None and est_d is not None else None
        est_c=est_b+M/2 if est_b is not None and M is not None else None
        frente=frontal(scan)
        # El frente debe seguir libre al menos 1m más allá del centro estimado.
        libre=est_c is not None and frente is not None and frente>est_c-s_robot+1.0
        estable=(len(self.bordes_i)==N_CONFIRMACION and
                 max(self.bordes_i)-min(self.bordes_i)<=TOL_ESTABILIDAD and
                 max(self.bordes_d)-min(self.bordes_d)<=TOL_ESTABILIDAD)
        if estable and libre:self.racha+=1
        else:self.racha=0
        if self.racha>=N_CONFIRMACION:self.confirmado=True
        estado=('CRUCE_CONFIRMADO' if self.confirmado else
                'CANDIDATO' if apertura else 'PASILLO_INICIAL')
        self.csv.writerow({'fecha':datetime.now().isoformat(timespec='milliseconds'),
            'estado':estado,'dist_izq':dI,'dist_der':dD,'ancho_est':M,
            'ancho_congelado':self.ancho_congelado,'borde_izq_odom':est_i,
            'borde_der_odom':est_d,'diferencia_bordes':abs(est_i-est_d) if est_b is not None else None,
            'centro_odom':est_c,'centro_desde_robot':est_c-s_robot if est_c is not None else None,
            'frente_m':frente,'continuidad_frontal':int(libre),'confirmaciones':self.racha,
            'cruce_confirmado':int(self.confirmado)})
        self.fh.flush()
        ahora=time.monotonic()
        if ahora-self.ultimo_log>=PERIODO_LOG or self.ultimo_estado!=estado:
            self.ultimo_log=ahora; self.ultimo_estado=estado
            def fmt(x):return f'{x:.3f}' if x is not None else '—'
            self.get_logger().info(
                f'{estado}: M={fmt(M)} m (congelado={self.ancho_congelado is not None}); '
                f'bordeI={fmt(est_i)} bordeD={fmt(est_d)} (odom proyectada); '
                f'centro={fmt(est_c)}; faltante={fmt(est_c-s_robot if est_c is not None else None)}; '
                f'frente={fmt(frente)}; libre={libre}; racha={self.racha}/{N_CONFIRMACION}')

    def cerrar(self):
        if not self.fh.closed:self.fh.close()

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--csv',default=str(Path(__file__).resolve().parent/'resultados_intersecciones'/'diagnostico_cruce.csv'))
    a=p.parse_args()
    rclpy.init();n=DiagnosticoCruce(a.csv)
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:
        n.cerrar();n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
