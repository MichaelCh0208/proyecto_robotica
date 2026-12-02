#!/usr/bin/env python3
"""Fase 4.2: reconocimiento y aproximación supervisada al centro de un cruce +.

Sin mapa global ni coordenadas del SDF. Necesita LiDAR /scan, odometría /odom,
y puente /cmd_vel compatible con geometry_msgs/msg/TwistStamped.

Por defecto PASIVO. --mover permite movimiento hasta el centro, SIN giros.
El nodo debe iniciarse desde un pasillo recto, con el robot quieto; no
teletransportar durante una ejecución. Ensayo de simulación, no garantía física.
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
from soporte_integracion.geometria_cruce import (referencia_lateral,
    borde_proximo, frontal, proyectar_borde_en_odom, yaw_odom)

# Parámetros de PRUEBA: conservar la lógica geométrica validada en fase 4.1.
N_ANCHOS=5
N_BORDES=5
N_RACHA=5
TOL_BORDES=.08
TOL_ESTABILIDAD=.05
OFFSET_LIDAR_X=-.035
MAX_EDAD=.8
MAX_ARRANQUE=12.
MAX_TIEMPO=210.
V_BUSCAR=.040
V_APROX=.020
V_CERCA=.012
W_MAX=.20
TOL_CENTRO=.025
MAX_ANGULO_REF=math.radians(8)
MAX_DESVIO_LATERAL=.065
MAX_AVANCE_SIN_PAREDES=.60
DISTANCIA_SEGURIDAD=.20
DISTANCIA_FRONTAL_MIN=.35
REPOSO=.8


def wrap(a):return math.atan2(math.sin(a), math.cos(a))
def xy(o):return (o.pose.pose.position.x,o.pose.pose.position.y)
def proyectar(pos,yaw_ref):return pos[0]*math.cos(yaw_ref)+pos[1]*math.sin(yaw_ref)
def lateral(pos,yaw_ref):return -pos[0]*math.sin(yaw_ref)+pos[1]*math.cos(yaw_ref)
def fmt(x):return '—' if x is None else f'{x:.3f}'


def obstaculo_cercano(scan):
    dist=[float(r) for r in scan.ranges
          if math.isfinite(r) and scan.range_min<=r<=scan.range_max]
    return min(dist) if dist else None


class AproximacionCruce(Node):
    def __init__(self,mover):
        super().__init__('aproximacion_cruce_cuatro_direcciones')
        self.mover=mover
        self.pub=self.create_publisher(TwistStamped,'/cmd_vel',10) if mover else None
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/odom',self.on_odom,10)
        self.create_timer(.05,self.control)
        self.estado='ESPERA'
        self.terminado=False
        self.razon=''
        self.t0=time.monotonic()
        self.last_log=0.
        self.last_scan=None
        self.last_odom=None
        self.scan=None
        self.odom=None
        self.old_xy=None
        self.yaw_ref=None
        self.inicio_lateral=None
        self.ancho_muestras=deque(maxlen=N_ANCHOS)
        self.ancho_congelado=None
        self.bordes_i=deque(maxlen=N_BORDES)
        self.bordes_d=deque(maxlen=N_BORDES)
        self.racha=0
        self.candidato=None
        self.objetivo=None
        self.origen_objetivo=None
        self.perdida=None
        self.t_parada=None
        self.dI=None
        self.dD=None
        self.frente=None
        self.ey=None
        self.ultimo_v=0.
        self.ultimo_w=0.
        folder=Path(__file__).resolve().parent/'resultados_intersecciones'
        folder.mkdir(parents=True,exist_ok=True)
        self.csv_path=folder/('aproximacion_cruce_'+('movimiento_' if mover else 'pasivo_')+
            datetime.now().strftime('%Y%m%d_%H%M%S')+'.csv')
        self.fh=self.csv_path.open('w',newline='',encoding='utf-8')
        self.csv=csv.writer(self.fh)
        self.csv.writerow(['segundos','estado','ancho_m','borde_I_odom','borde_D_odom',
            'centro_odom','restante_m','frente_m','error_lateral_m','error_yaw_deg',
            'v_m_s','w_rad_s','racha','comentario'])
        self.get_logger().info('FASE 4.2 '+('MOVIMIENTO AUTORIZADO' if mover else 'DIAGNÓSTICO PASIVO')+
            '; meta=centro; SIN GIRO. CSV='+str(self.csv_path))

    def publicar(self,v=0.,w=0.):
        self.ultimo_v=v
        self.ultimo_w=w
        if self.pub is None:return
        m=TwistStamped()
        m.header.stamp=self.get_clock().now().to_msg()
        m.header.frame_id='base_link'
        m.twist.linear.x=float(v)
        m.twist.angular.z=float(w)
        self.pub.publish(m)

    def set_estado(self,s,nota):
        if self.estado!=s:
            self.estado=s
            self.get_logger().info('ESTADO → '+s+' | '+nota)

    def fallar(self,msg):
        if self.terminado:return
        self.publicar()
        self.terminado=True
        self.razon='PARADA DE SEGURIDAD: '+msg
        self.get_logger().error(self.razon)

    def terminar(self,msg):
        if self.terminado:return
        self.publicar()
        self.terminado=True
        self.razon='ENSAYO TERMINADO: '+msg
        self.get_logger().info(self.razon)

    def on_odom(self,o):
        p=xy(o);yaw=yaw_odom(o)
        if not all(map(math.isfinite,(*p,yaw,o.twist.twist.linear.x,o.twist.twist.angular.z))):
            self.fallar('Odometría no finita');return
        if self.old_xy is not None and self.mover and math.dist(self.old_xy,p)>.10:
            self.fallar('Salto odométrico > 0.10 m: se teletransportó el robot');return
        self.old_xy=p
        self.odom=o
        self.last_odom=time.monotonic()

    def on_scan(self,s):
        if not s.ranges or s.angle_increment<=0:return
        self.scan=s
        self.last_scan=time.monotonic()
        # La seguridad frontal debe inicializarse incluso si /odom aun no llega
        # o todavia no se ha fijado el rumbo de referencia.
        self.frente=frontal(s)
        if self.yaw_ref is None or self.odom is None:return
        dI=referencia_lateral(s,'izquierda')
        dD=referencia_lateral(s,'derecha')
        self.dI,self.dD=dI,dD
        bi=borde_proximo(s,'izquierda',dI) if dI is not None else None
        bd=borde_proximo(s,'derecha',dD) if dD is not None else None
        apertura=bi is not None or bd is not None
        if not apertura and self.ancho_congelado is None and dI is not None and dD is not None:
            w=dI+dD
            if .45<w<1.20:self.ancho_muestras.append(w)
        if apertura and self.ancho_congelado is None and len(self.ancho_muestras)==N_ANCHOS:
            self.ancho_congelado=statistics.median(self.ancho_muestras)
        M=self.ancho_congelado or (statistics.median(self.ancho_muestras)
            if len(self.ancho_muestras)==N_ANCHOS else None)
        self.ey=(dI-dD)/2 if dI is not None and dD is not None else None
        if self.estado not in ('BUSCAR_CRUCE','ESPERA'):
            return  # Objetivo ya fijado: no recalcularlo con paredes que desaparecen.
        yaw=yaw_odom(self.odom)
        angerr=wrap(yaw-self.yaw_ref)
        bien_orientado=abs(angerr)<MAX_ANGULO_REF
        sI=proyectar_borde_en_odom(self.odom,self.yaw_ref,OFFSET_LIDAR_X+bi[0]) if bi and bien_orientado else None
        sD=proyectar_borde_en_odom(self.odom,self.yaw_ref,OFFSET_LIDAR_X+bd[0]) if bd and bien_orientado else None
        compatible=M is not None and sI is not None and sD is not None and abs(sI-sD)<=TOL_BORDES
        if compatible:
            self.bordes_i.append(sI)
            self.bordes_d.append(sD)
        else:
            self.bordes_i.clear();self.bordes_d.clear();self.racha=0
        if len(self.bordes_i)<N_BORDES:
            self.candidato=None
            return
        estable=(max(self.bordes_i)-min(self.bordes_i)<=TOL_ESTABILIDAD and
            max(self.bordes_d)-min(self.bordes_d)<=TOL_ESTABILIDAD)
        bI=statistics.median(self.bordes_i)
        bD=statistics.median(self.bordes_d)
        centro=(bI+bD)/2+M/2
        s_actual=proyectar(xy(self.odom),self.yaw_ref)
        libre=(self.frente is not None and self.frente>centro-s_actual+1.0)
        if estable and libre:
            self.racha+=1
            self.candidato=(bI,bD,centro)
        else:
            self.racha=0;self.candidato=None

    def publicador_externo(self):
        if not self.mover:return False
        try:
            return any(pub.node_name!=self.get_name() for pub in
                self.get_publishers_info_by_topic('/cmd_vel'))
        except Exception:return True

    def registrar(self,comentario='',restante=None):
        if self.odom is None:return
        p=xy(self.odom)
        err=math.degrees(wrap(yaw_odom(self.odom)-self.yaw_ref)) if self.yaw_ref is not None else None
        c=self.candidato[2] if self.candidato is not None else self.objetivo
        i=self.candidato[0] if self.candidato is not None else None
        d=self.candidato[1] if self.candidato is not None else None
        M=self.ancho_congelado or (statistics.median(self.ancho_muestras)
            if len(self.ancho_muestras)==N_ANCHOS else None)
        self.csv.writerow([f'{time.monotonic()-self.t0:.3f}',self.estado,fmt(M),fmt(i),fmt(d),
            fmt(c),fmt(restante),fmt(self.frente),fmt(self.ey),fmt(err),
            f'{self.ultimo_v:.4f}',f'{self.ultimo_w:.4f}',self.racha,comentario])
        self.fh.flush()
        if time.monotonic()-self.last_log>1.0:
            self.last_log=time.monotonic()
            self.get_logger().info(f'{self.estado}: {comentario}; M={fmt(M)}; '
                f'centro={fmt(c)}; restante={fmt(restante)}; ey={fmt(self.ey)}; '
                f'yaw_err={fmt(err)}°; frente={fmt(self.frente)}; '
                f'racha={self.racha}/{N_RACHA}; v={self.ultimo_v:.3f}; w={self.ultimo_w:+.3f}')

    def control(self):
        if self.terminado:
            self.publicar();return
        now=time.monotonic()
        if now-self.t0>MAX_TIEMPO:
            self.fallar('Tiempo máximo de ensayo excedido');return
        if self.odom is None or self.scan is None:
            self.publicar()
            if now-self.t0>MAX_ARRANQUE:self.fallar('No llegan /odom o /scan')
            return
        if now-self.last_odom>MAX_EDAD or now-self.last_scan>MAX_EDAD:
            self.fallar('LiDAR u odometría obsoletos');return
        if self.publicador_externo():
            self.fallar('Otro publicador /cmd_vel activo: cerrar teleoperación');return
        if self.yaw_ref is None:self.yaw_ref=yaw_odom(self.odom)
        if self.frente is None:
            # Un barrido puede recibirse antes de disponer de todas las
            # referencias. Esperar una lectura valida sin ordenar avance.
            self.publicar()
            if now-self.t0>MAX_ARRANQUE:
                self.fallar('No hay lectura frontal interpretable tras la inicializacion')
            return
        if math.isfinite(self.frente) and self.frente<=DISTANCIA_FRONTAL_MIN:
            self.fallar('Obstáculo frontal demasiado cercano');return
        cerca=obstaculo_cercano(self.scan)
        if cerca is not None and cerca<=DISTANCIA_SEGURIDAD:
            self.fallar('Obstáculo dentro de la reserva LiDAR de seguridad');return
        p=xy(self.odom)
        err_yaw=wrap(yaw_odom(self.odom)-self.yaw_ref)
        if self.estado=='ESPERA':
            self.publicar()
            tw=self.odom.twist.twist
            if abs(tw.linear.x)>.005 or abs(tw.angular.z)>.02:
                self.fallar('El robot debe estar quieto al comenzar');return
            if len(self.ancho_muestras)==N_ANCHOS and self.ey is not None:
                self.inicio_lateral=lateral(p,self.yaw_ref)+self.ey  # eje central: e_y = centro_y - robot_y
                self.set_estado('BUSCAR_CRUCE','Cinco observaciones de ancho confirmadas')
            elif now-self.t0>MAX_ARRANQUE:
                self.fallar('No fue posible confirmar el ancho inicial');return
            return
        if self.estado=='BUSCAR_CRUCE':
            if abs(err_yaw)>MAX_ANGULO_REF:
                self.fallar('Rumbo desviado al buscar el cruce');return
            if self.racha>=N_RACHA and self.candidato is not None:
                bI,bD,c=self.candidato
                restante=c-proyectar(p,self.yaw_ref)
                if not(.35<=restante<=1.7):
                    self.fallar('Centro estimado demasiado cerca/lejos para la maniobra');return
                if self.ey is None or abs(self.ey)>.025:
                    self.publicar()
                    self.registrar('Cruce detectado; falta centrado previo')
                    return
                self.objetivo=c
                self.origen_objetivo=proyectar(p,self.yaw_ref)
                self.set_estado('APROXIMAR',f'Centro={c:.3f} odom; faltante={restante:.3f} m; bordes=({bI:.3f},{bD:.3f}); M={self.ancho_congelado:.3f}')
            else:
                if self.ey is None:
                    self.fallar('Paredes laterales perdidas antes de confirmar el cruce');return
                if abs(self.ey)>.08:
                    self.fallar('Error lateral excesivo al buscar el cruce');return
                w=max(-W_MAX,min(W_MAX,2.0*self.ey-1.3*err_yaw))
                if abs(self.ey)<.005 and abs(err_yaw)<math.radians(.5):w=0.
                self.publicar(V_BUSCAR,w)
                self.registrar('Buscar bordes compatibles y continuidad')
                return
        if self.estado=='APROXIMAR':
            restante=self.objetivo-proyectar(p,self.yaw_ref)
            if restante<=TOL_CENTRO:
                self.publicar()
                self.t_parada=now
                self.set_estado('PARADA_CENTRO',f'Faltante odométrico={restante:.3f} m')
                self.registrar('Centro alcanzado',restante)
                return
            if abs(err_yaw)>MAX_ANGULO_REF:
                self.fallar('Rumbo odométrico desviado');return
            # Cuando desaparecen paredes, el error lateral se sigue con odometría relativa.
            ey_odom=self.inicio_lateral-lateral(p,self.yaw_ref)
            if abs(ey_odom)>MAX_DESVIO_LATERAL:
                self.fallar('Desviación lateral excesiva');return
            dos_paredes=self.dI is not None and self.dD is not None and self.ey is not None
            if dos_paredes:
                self.perdida=None
                ey=self.ey
                modo='dos_paredes'
            else:
                if self.perdida is None:self.perdida=proyectar(p,self.yaw_ref)
                if proyectar(p,self.yaw_ref)-self.perdida>MAX_AVANCE_SIN_PAREDES:
                    self.fallar('Avance excesivo sin paredes');return
                ey=ey_odom
                modo='odometria_temporal'
            w=max(-W_MAX,min(W_MAX,2.0*ey-1.3*err_yaw))
            if abs(ey)<.005 and abs(err_yaw)<math.radians(.5):w=0.
            v=V_APROX if restante>.16 else V_CERCA
            self.publicar(v,w)
            self.registrar(modo,restante)
            return
        if self.estado=='PARADA_CENTRO':
            self.publicar()
            if now-self.t_parada>=REPOSO:
                resto=self.objetivo-proyectar(p,self.yaw_ref)
                ey_odom=self.inicio_lateral-lateral(p,self.yaw_ref)
                if abs(resto)>.045 or abs(ey_odom)>MAX_DESVIO_LATERAL:
                    self.fallar('Pose cambió durante la parada');return
                self.terminar(f'Centro estimado alcanzado; restante={resto:.3f} m; '
                    f'desvío lateral odométrico={ey_odom:.3f} m. SIN GIRO.')

    def cerrar(self):
        self.publicar()
        if not self.fh.closed:self.fh.close()


def main():
    p=argparse.ArgumentParser(description='Fase 4.2: llegar al centro del cruce + sin girar')
    g=p.add_mutually_exclusive_group()
    g.add_argument('--diagnostico',action='store_true',help='Solo observa: modo por defecto')
    g.add_argument('--mover',action='store_true',help='Permite publicar /cmd_vel TwistStamped')
    a=p.parse_args()
    rclpy.init()
    n=AproximacionCruce(a.mover)
    try:
        while rclpy.ok() and not n.terminado:
            rclpy.spin_once(n,timeout_sec=.1)
    except KeyboardInterrupt:
        n.get_logger().warn('Interrupción; enviando velocidad cero')
    finally:
        n.cerrar();n.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
