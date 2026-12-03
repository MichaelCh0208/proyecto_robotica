#!/usr/bin/env python3
"""Paso 14.2A: salida frontal ACOTADA desde N0 hasta reconfirmar dos paredes.

No modifica DFS ni registra N1. Por defecto diagnóstico pasivo. --mover
requiere comprobación en vivo; no se basa en autoriza_movimiento del precheck.
La salida se considera terminada solo tras cinco barridos geométricos nuevos
compatibles y verificación de reposo. NO sigue hasta otro nodo.
"""
from __future__ import annotations
import argparse
import json
import math
import sys
import time
from pathlib import Path

from precheck_salida_n0_dfs import validar_documentos, evaluar, PrecheckError, wrap

V_ENTRADA = 0.013
MAX_W = 0.10
MAX_AVANCE = 0.78
MAX_LATERAL = 0.065
MAX_ANGULO = math.radians(8)
FRENTE_MIN = 0.45
OBSTACULO_MIN = 0.20
MAX_EDAD = 0.7
CONFIRMACIONES = 5
REPOSO_MUESTRAS = 5


def proyeccion(p0, p, rumbo):
    dx,dy=p[0]-p0[0],p[1]-p0[1]
    return (dx*math.cos(rumbo)+dy*math.sin(rumbo),
            -dx*math.sin(rumbo)+dy*math.cos(rumbo))


def evaluar_seguridad(p0, pose, rumbo, f, dist_min, *, max_avance=MAX_AVANCE):
    if any(not isinstance(v,(int,float)) or isinstance(v,bool) or not math.isfinite(v)
           for v in (*p0,*pose,rumbo,dist_min)):
        raise ValueError('Lectura de pose/distancia invalida')
    if f is None or isinstance(f,bool) or not isinstance(f,(int,float)) or math.isnan(f) or f<=0:
        raise ValueError('Frente sin medida interpretable')
    avance,lat=proyeccion(p0,pose[:2],rumbo)
    error=wrap(pose[2]-rumbo)
    if avance < -0.025 or avance > max_avance:
        raise ValueError('Limite de desplazamiento excedido')
    if abs(lat)>MAX_LATERAL or abs(error)>MAX_ANGULO:
        raise ValueError('Deriva lateral o angular excesiva')
    if f<=FRENTE_MIN or dist_min<=OBSTACULO_MIN:
        raise ValueError('Obstaculo a distancia insegura')
    return avance,lat,error


def comando_entrada(lat,error):
    w=max(-MAX_W,min(MAX_W,-1.5*error-.9*lat))
    return V_ENTRADA,w


def actualizar_racha(racha, nuevo_scan, paredes_ok, angulo_coherente):
    return (racha+1 if paredes_ok and angulo_coherente else 0) if nuevo_scan else racha


def resolver_configuracion(ensayo, decision, precheck):
    contexto=validar_documentos(ensayo,decision)
    j=json.loads(Path(precheck).read_text(encoding='utf8'))
    if (j.get('estado')!='precheck_pasivo_correcto' or j.get('autoriza_movimiento') is not False or
        j.get('sesion_odom')!=contexto['sesion_odom'] or (j.get('nodo'),j.get('salida'))!=('N0','frente')):
        raise ValueError('Precheck incongruente con ensayo y decision')
    return contexto


def ejecutar(args):
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from geometry_msgs.msg import TwistStamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
    except ImportError as e:
        raise RuntimeError('ROS 2 Jazzy no disponible; ejecutar source /opt/ros/jazzy/setup.bash') from e

    control=Path(__file__).resolve().parents[1]/'control'
    if not (control/'soporte_integracion'/'recuperacion_pasillo_l_v2.py').is_file():
        raise RuntimeError('Falta modulo de geometria existente de fase 4.4')
    sys.path.insert(0,str(control))
    from soporte_integracion.recuperacion_pasillo_l_v2 import (
        recta_pared_derecha,recta_pared_izquierda,paredes_compatibles)
    from soporte_integracion.geometria_cruce import frontal
    from aproximacion_cruce_cuatro_direcciones import obstaculo_cercano

    contexto=resolver_configuracion(args.ensayo,args.decision,args.precheck)
    if not rclpy.ok():rclpy.init()
    class Salida(Node):
        def __init__(self):
            super().__init__('salida_frontal_n0_dfs')
            self.scan=None;self.odom=None;self.tscan=None;self.todom=None
            self.ns=0;self.no=0;self.racha=0;self.ultimo_barrido=0
            self.ref=None;self.inicio=None;self.estable=0;self.estado='PRECHECK'
            self.ancho=None;self.inicio_t=time.monotonic();self.terminal=None
            self.causa='';self.avance=0.;self.treposo=0.;self.ultimo_odom_reposo=-1
            self.od_muestras=[];self.scan_muestras=[]
            self.pub=self.create_publisher(TwistStamped,'/cmd_vel',10) if args.mover else None
            self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
            self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        def on_odom(self,msg):
            now=time.monotonic();self.odom=msg;self.todom=now;self.no+=1
            q=msg.pose.pose.orientation;p=msg.pose.pose.position
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            self.od_muestras.append({'marca':stamp,'x':p.x,'y':p.y,'yaw':yaw,
                'v':msg.twist.twist.linear.x,'w':msg.twist.twist.angular.z})
            self.od_muestras=self.od_muestras[-7:]
        def on_scan(self,msg):
            self.scan=msg;self.tscan=time.monotonic();self.ns+=1
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            inds=[i for i in range(len(msg.ranges)) if abs(wrap(msg.angle_min+i*msg.angle_increment))<=math.radians(12)]
            self.scan_muestras.append({'marca':stamp,'frontal':[float(msg.ranges[i]) for i in inds],
                'range_max':float(msg.range_max)})
            self.scan_muestras=self.scan_muestras[-7:]
        def cmd(self,v=0.,w=0.):
            if self.pub:
                msg=TwistStamped();msg.header.stamp=self.get_clock().now().to_msg();msg.header.frame_id='base_footprint'
                msg.twist.linear.x=float(v);msg.twist.angular.z=float(w);self.pub.publish(msg)
        def terminar(self,exito,motivo):
            self.cmd();self.estado='TERMINADO' if exito else 'FALLO'
            self.causa=motivo;self.terminal=exito
            self.get_logger().info(('COMPLETADO: ' if exito else 'PARADA SEGURA: ')+motivo)
        def otros_publicadores(self):
            info=self.get_publishers_info_by_topic('/cmd_vel')
            return len(info)!=(1 if args.mover else 0) or any(x.node_name!=self.get_name() for x in info)
        def paso(self):
            if self.terminal is not None:return
            now=time.monotonic()
            if now-self.inicio_t>args.max_segundos:
                self.terminar(False,'Tiempo limite excedido');return
            if self.tscan is None or self.todom is None:
                return
            if now-self.tscan>MAX_EDAD or now-self.todom>MAX_EDAD:
                self.terminar(False,'Sensor obsoleto');return
            if self.otros_publicadores():
                self.terminar(False,'Otro publicador /cmd_vel activo');return
            if self.estado=='PRECHECK':
                if len(self.od_muestras)<5 or len(self.scan_muestras)<5:return
                # Revalidar en vivo al arrancar: la evidencia offline NO autoriza motores.
                try:
                    evaluar(contexto,self.od_muestras[-5:],self.scan_muestras[-5:],0)
                    p=self.od_muestras[-1]
                    self.ref=p['yaw'];self.inicio=(p['x'],p['y'])
                    init=json.loads((Path(args.ensayo)/'inicio_copia.json').read_text())
                    self.ancho=init['geometria_local']['ancho_estimado_m']
                    if not .55<=self.ancho<=1.0:raise ValueError('Ancho del pasillo no valido')
                except (ValueError,KeyError,TypeError) as e:
                    self.terminar(False,'Precheck en vivo rechazado: '+str(e));return
                self.estado='SALIR_CRUCE';self.ultimo_barrido=self.ns
                self.get_logger().info('PRECHECK EN VIVO OK; salida frontal acotada; SIN DFS ni N1')
                return
            p=self.od_muestras[-1]
            try:
                f=frontal(self.scan);dm=obstaculo_cercano(self.scan)
                if dm is None:raise ValueError('Sin barridos para obstaculos')
                av,lat,err=evaluar_seguridad(self.inicio,(p['x'],p['y'],p['yaw']),self.ref,f,dm)
                self.avance=av
            except ValueError as e:
                self.terminar(False,str(e));return
            if self.estado=='SALIR_CRUCE':
                if self.ns!=self.ultimo_barrido:
                    self.ultimo_barrido=self.ns
                    dr=recta_pared_derecha(self.scan)
                    dl=recta_pared_izquierda(self.scan)
                    compatible=paredes_compatibles(dr,dl,self.ancho)
                    coherente=(compatible and abs(wrap(dr[1]-err))<=math.radians(5))
                    self.racha=actualizar_racha(self.racha,True,compatible,coherente)
                    if self.racha>=CONFIRMACIONES:
                        self.estado='REPOSO';self.treposo=now;self.estable=0
                        self.cmd();self.get_logger().info('PAREDES RECONFIRMADAS; deteniendo para validar reposo')
                        return
                if self.avance>=MAX_AVANCE-0.02:
                    self.terminar(False,'No se confirmaron dos paredes dentro del tramo');return
                v,w=comando_entrada(lat,err)
                # Sin movimiento en diagnóstico: no genera un falso éxito por inmovilidad.
                if args.mover:self.cmd(v,w)
                return
            if self.estado=='REPOSO':
                self.cmd()
                if self.ns!=self.ultimo_barrido:
                    self.ultimo_barrido=self.ns
                    dr=recta_pared_derecha(self.scan);dl=recta_pared_izquierda(self.scan)
                    if not paredes_compatibles(dr,dl,self.ancho):
                        self.terminar(False,'Paredes perdidas durante el reposo');return
                if self.no!=self.ultimo_odom_reposo:
                    self.ultimo_odom_reposo=self.no
                    if abs(p['v'])<=.005 and abs(p['w'])<=.02:
                        self.estable+=1
                    else:self.estable=0
                if now-self.treposo>=.8 and self.estable>=REPOSO_MUESTRAS:
                    self.terminar(True,'Dos paredes estables y reposo; detener aqui; N1 NO registrado')
    node=Salida()
    try:
        if args.mover:
            # Dar tiempo a ROS para descubrir su propio publicador antes del precheck.
            node.get_logger().warning('MOVIMIENTO ACTIVO SIMULADO: supervisar Gazebo; Ctrl+C detiene')
        while rclpy.ok() and node.terminal is None:
            rclpy.spin_once(node,timeout_sec=.05)
            node.paso()
    except KeyboardInterrupt:
        # Primer Ctrl+C puede invalidar contexto; evitar publicaciones ilegales.
        if rclpy.ok():
            try:node.terminar(False,'Interrupcion por usuario')
            except Exception:pass
    finally:
        if rclpy.ok():
            for _ in range(3):
                try:node.cmd();rclpy.spin_once(node,timeout_sec=.02)
                except Exception:break
        resultado={'tipo':'salida_frontal_n0_acotada','sesion_odom':contexto['sesion_odom'],
            'estado':'paredes_recuperadas' if node.terminal is True else 'incompleto',
            'avance_m':round(node.avance,4),'barridos_consecutivos':node.racha,
            'movimiento_real':bool(args.mover),'registra_nodo_dfs':False,
            'registra_arista_dfs':False,'motivo':node.causa}
        args.salida.parent.mkdir(parents=True,exist_ok=True)
        with args.salida.open('x',encoding='utf8') as f:json.dump(resultado,f,indent=2,ensure_ascii=False);f.write('\n')
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    print(json.dumps(resultado,indent=2,ensure_ascii=False))
    return 0 if node.terminal is True else 1


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--ensayo',required=True,type=Path)
    ap.add_argument('--decision',required=True,type=Path)
    ap.add_argument('--precheck',required=True,type=Path)
    ap.add_argument('--salida',required=True,type=Path)
    mode=ap.add_mutually_exclusive_group()
    mode.add_argument('--mover',action='store_true')
    mode.add_argument('--diagnostico',action='store_true')
    ap.add_argument('--max-segundos',type=float,default=75.0)
    a=ap.parse_args()
    if not (math.isfinite(a.max_segundos) and 0<a.max_segundos<=120):ap.error('Tiempo fuera de limites')
    if not a.mover:
        # Diagnóstico solo valida documentos; no crea un publicador ni consume el plazo
        # de un supuesto movimiento.
        try:
            c=resolver_configuracion(a.ensayo,a.decision,a.precheck)
            print(json.dumps({'estado':'diagnostico_documental_correcto',
                'sesion_odom':c['sesion_odom'],'autoriza_movimiento':False,
                'advertencia':'Sin ROS ni movimiento: no se recuperaron paredes'},indent=2,ensure_ascii=False))
            return 0
        except (OSError,ValueError,KeyError,TypeError) as e:
            ap.exit(1,f'DIAGNOSTICO RECHAZADO: {e}\n')
    try:return ejecutar(a)
    except (OSError,ValueError,RuntimeError,KeyError,TypeError) as e:
        ap.exit(1,f'SALIDA RECHAZADA: {e}\n')

if __name__=='__main__':raise SystemExit(main())
