#!/usr/bin/env python3
"""Ensayo de integración SIN ROS ni Gazebo, con LiDAR ideal de segmentos SDF.

Reproduce geometría y comandos en un modelo cinemático idealizado; NO es
validación de sensores de Gazebo, del puente ROS o de colisiones reales.
"""
import math
import os
import sys
import types
import time
from pathlib import Path
from types import SimpleNamespace as NS

CARPETA=Path(__file__).resolve().parents[1] / 'navegacion_autonoma'
sys.path.insert(0,str(CARPETA))

# Entorno falso de ROS 2, solo para pruebas de transiciones y cálculos.
class FakeLogger:
    def __init__(self): self.messages=[]
    def info(self,s): self.messages.append(('INFO',s))
    def warn(self,s): self.messages.append(('WARN',s))
    def error(self,s): self.messages.append(('ERROR',s))

class FakePublisher:
    def __init__(self): self.v=0.;self.w=0.
    def publish(self,msg): self.v=msg.twist.linear.x;self.w=msg.twist.angular.z

class FakeNode:
    def __init__(self,*args): self.logger=FakeLogger()
    def create_publisher(self,*a): return FakePublisher()
    def create_subscription(self,*a): pass
    def get_logger(self): return self.logger
    def get_clock(self): return NS(now=lambda: NS(to_msg=lambda:None))
    def get_name(self): return 'navegacion_l_integrada'
    def get_publishers_info_by_topic(self,*a): return []

class FakeTwistStamped:
    def __init__(self):
        self.header=NS(stamp=None,frame_id='')
        self.twist=NS(linear=NS(x=0.),angular=NS(z=0.))

class FakeOdometry: pass
class FakeLaserScan: pass

def instalar_stub():
    items={
      'rclpy':{'ok':lambda:True},
      'rclpy.node':{'Node':FakeNode},
      'rclpy.qos':{'qos_profile_sensor_data':object()},
      'geometry_msgs':{},
      'geometry_msgs.msg':{'TwistStamped':FakeTwistStamped},
      'nav_msgs':{},
      'nav_msgs.msg':{'Odometry':FakeOdometry},
      'sensor_msgs':{},
      'sensor_msgs.msg':{'LaserScan':FakeLaserScan},
    }
    for name,attrs in items.items():
        mod=types.ModuleType(name)
        mod.__dict__.update(attrs)
        sys.modules[name]=mod

instalar_stub()
import navegacion_l_integrada as app
from geometria_l import SEGMENTOS

def cruz(a,b): return a[0]*b[1]-a[1]*b[0]

def rayo_segmento(p,u,a,b):
    v=(b[0]-a[0],b[1]-a[1]); den=cruz(u,v)
    if abs(den)<1e-10: return math.inf
    ap=(a[0]-p[0],a[1]-p[1])
    t=cruz(ap,v)/den
    s=cruz(ap,u)/den
    return t if t>0.02 and -1e-9<=s<=1+1e-9 else math.inf

def scan_ideal(x,y,yaw):
    sx=x-0.035*math.cos(yaw)
    sy=y-0.035*math.sin(yaw)
    rangos=[]
    for i in range(360):
        a=yaw+math.radians(i)
        u=(math.cos(a),math.sin(a))
        r=min(rayo_segmento((sx,sy),u,p,q) for p,q in SEGMENTOS)
        rangos.append(r if 0.12<=r<=3.5 else math.inf)
    return NS(ranges=rangos,angle_min=0.0,angle_increment=math.tau/360,
              range_min=0.12,range_max=3.5)

def odom_ideal(x,y,yaw,v=0,w=0):
    qz=math.sin(yaw/2);qw=math.cos(yaw/2)
    return NS(pose=NS(pose=NS(position=NS(x=x,y=y,z=0),orientation=NS(x=0,y=0,z=qz,w=qw))),
              twist=NS(twist=NS(linear=NS(x=v,y=0,z=0),angular=NS(z=w,x=0,y=0))))

def probar(hasta='final'):
    original=time.monotonic
    reloj=[0.0]
    time.monotonic=lambda:reloj[0]
    try:
        n=app.NavegacionL(mover=True,hasta=hasta)
        x=y=yaw=v=w=0.
        estados=[]
        dt=0.05
        for step in range(int(240/dt)):
            reloj[0]+=dt
            # Dinámica ideal de un robot diferencial; este ensayo NO modela deslizamiento.
            yaw=(yaw+w*dt+math.pi)%(2*math.pi)-math.pi
            x+=v*math.cos(yaw)*dt
            y+=v*math.sin(yaw)*dt
            if step%4==0:
                n.recibir_scan(scan_ideal(x,y,yaw))
            n.recibir_odom(odom_ideal(x,y,yaw,v,w))
            previo=n.estado
            n.control()
            if previo!=n.estado: estados.append(n.estado)
            v,w=(n.pub.v,n.pub.w)
            if n.finalizado: break
        n.archivo.close()
        print('OBJETIVO',hasta,'ESTADO',n.estado,'MOTIVO',n.resultado)
        print('POSE x={:.4f}, y={:.4f}, yaw={:.3f}°, width={}'.format(x,y,math.degrees(yaw),n.M_nuevo))
        print('TRANSICIONES:', ' -> '.join(estados))
        assert n.estado=='FIN', [m for m in n.logger.messages[-5:]]
        assert abs(yaw)<0.2 if hasta=='aproximacion' else True
        if hasta in ('giro','recuperacion','final'):
            assert math.radians(87)<yaw<math.radians(92)
        if hasta in ('recuperacion','final'):
            assert n.recuperacion_confirmada
        if hasta=='final':
            assert abs(x-2.60)<0.03
            assert 2.45<y<2.6
        return n
    finally:
        time.monotonic=original

if __name__=='__main__':
    for meta in ('aproximacion','giro','recuperacion','final'):
        probar(meta)
