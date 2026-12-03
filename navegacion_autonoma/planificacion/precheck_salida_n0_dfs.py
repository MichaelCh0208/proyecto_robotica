#!/usr/bin/env python3
"""Paso 14.1: precheck PASIVO de la salida 'frente' desde N0.

Nunca publica /cmd_vel ni concede autorización DFS ejecutable.
Utiliza el ensayo confirmado del paso 12.3 y la previsualización del 13.
"""
from __future__ import annotations
import argparse
import json
import math
import statistics
import time
from pathlib import Path


class PrecheckError(ValueError):
    pass


def finite(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))


def leer(ruta):
    dato = json.loads(Path(ruta).read_text(encoding='utf-8'))
    if not isinstance(dato, dict):
        raise PrecheckError(f'JSON no es objeto: {ruta}')
    return dato


def validar_documentos(ensayo, decision):
    """Rechaza datos cruzados y decisiones distintas de N0/frente."""
    ensayo = Path(ensayo)
    previa = leer(ensayo / 'conexion_confirmada' / 'conexion_s_n0.json')
    reposo = leer(ensayo / 'reposo.json')
    reserva = leer(ensayo / 'reserva.json')
    inicio = leer(ensayo / 'inicio_copia.json')
    d = leer(decision)
    if previa.get('estado') != 'conexion_confirmada' or (previa.get('origen'),previa.get('destino')) != ('S','N0'):
        raise PrecheckError('Sin conexión S->N0 confirmada')
    sesion = previa.get('sesion_odom')
    if not sesion or any(x.get('sesion_odom') != sesion for x in (reserva,inicio,d)):
        raise PrecheckError('Documentos pertenecen a sesiones diferentes')
    if previa.get('id_maniobra') != reserva.get('id_maniobra') or d.get('conexion_previa') != previa.get('id_maniobra'):
        raise PrecheckError('Identidad de conexión inconsistente')
    if d.get('tipo') != 'previsualizacion_decision_n0' or d.get('autoriza_movimiento') is not False:
        raise PrecheckError('La decisión no es diagnóstico pasivo')
    if d.get('origen') != 'N0' or d.get('salida_regreso') != 'atras' or 'atras' not in d.get('salidas_exploradas',[]):
        raise PrecheckError('No se conoce el camino de regreso a S')
    meta = d.get('decision')
    if not isinstance(meta,dict) or (meta.get('tipo'),meta.get('salida')) != ('explorar','frente') or meta.get('giro_relativo_grados') != 0.0:
        raise PrecheckError('El movimiento previsto no es frontal')
    centro = previa.get('centro_n0_odom')
    pose = reposo.get('pose_odom')
    if not isinstance(centro,dict) or not isinstance(pose,dict):
        raise PrecheckError('Faltan coordenadas reales de N0')
    for item in (centro.get('x'),centro.get('y'),pose.get('x'),pose.get('y'),pose.get('yaw'),meta.get('rumbo_odom_llegada_rad')):
        if not finite(item): raise PrecheckError('Coordenada/rumbo inválidos')
    if math.hypot(pose['x']-centro['x'],pose['y']-centro['y']) > .14:
        raise PrecheckError('El reposo del ensayo no concuerda con el centro estimado')
    if abs(wrap(pose['yaw']-meta['rumbo_odom_llegada_rad'])) > 1e-6:
        raise PrecheckError('La decisión usa otro rumbo de llegada')
    return {'sesion_odom':sesion,'centro':centro,'pose_llegada':pose,'decision':meta}


def evaluar(preparacion, muestras_odom, muestras_scan, publicadores_cmd_vel=0, *,
            radio_max=.12, rumbo_max_deg=10, frontal_min=.60):
    """Validación finita sobre lecturas ya recibidas. No autoriza motores."""
    if not muestras_odom or len(muestras_odom) < 5 or not muestras_scan or len(muestras_scan)<5:
        raise PrecheckError('Faltan cinco lecturas nuevas de /odom y /scan')
    if publicadores_cmd_vel != 0:
        raise PrecheckError('Hay otro publicador activo en /cmd_vel')
    od = muestras_odom[-5:]
    sc = muestras_scan[-5:]
    ts_o = [p['marca'] for p in od]; ts_s = [p['marca'] for p in sc]
    if (any(not finite(t) for t in ts_o+ts_s) or len(set(ts_o)) != 5 or len(set(ts_s)) != 5 or
            any(b<=a for a,b in zip(ts_o,ts_o[1:])) or any(b<=a for a,b in zip(ts_s,ts_s[1:]))):
        raise PrecheckError('Lecturas repetidas o tiempos inválidos')
    centro = preparacion['centro']; yaw_ref = preparacion['pose_llegada']['yaw']
    dists=[]; yaws=[]
    for p in od:
        if any(not finite(p.get(k)) for k in ('x','y','yaw','v','w')):
            raise PrecheckError('Odometría no válida')
        d=math.hypot(p['x']-centro['x'],p['y']-centro['y']); a=abs(wrap(p['yaw']-yaw_ref))
        if d>radio_max or math.degrees(a)>rumbo_max_deg or abs(p['v'])>.015 or abs(p['w'])>.05:
            raise PrecheckError('Robot desplazado, desorientado o en movimiento')
        dists.append(d); yaws.append(math.degrees(a))
    # Requerir al menos 5 barridos cuyo sector frontal tenga suficiente cobertura.
    dist_f=[]
    for scan in sc:
        valores=scan.get('frontal')
        if not isinstance(valores,list) or len(valores)<5:
            raise PrecheckError('Sector frontal LiDAR insuficiente')
        # NaN, cero y negativos no sirven. +inf representa libre hasta range_max,
        # no distancia libre infinita.
        mx=scan.get('range_max')
        if not finite(mx) or mx<=0:
            raise PrecheckError('Rango LiDAR inválido')
        limpios=[]
        for x in valores:
            if isinstance(x,bool) or not isinstance(x,(int,float)) or math.isnan(x) or x<=0:
                continue
            limpios.append(min(x,mx))
        if len(limpios)<max(5,math.ceil(len(valores)*.8)):
            raise PrecheckError('Demasiados rayos frontales no válidos')
        # Menor valor del sector: un obstáculo frontal cercano veta la salida.
        m=min(limpios)
        if m<frontal_min:
            raise PrecheckError('Obstáculo frontal demasiado cercano')
        dist_f.append(m)
    return {'estado':'precheck_pasivo_correcto','sesion_odom':preparacion['sesion_odom'],
            'nodo':'N0','salida':'frente','distancia_centro_max_m':round(max(dists),5),
            'error_rumbo_max_grados':round(max(yaws),4),
            'distancia_frontal_min_m':round(min(dist_f),4),
            'barridos_validos':len(sc),'muestras_odom_validas':len(od),
            'autoriza_movimiento':False,
            'advertencia':'Verificación local pasiva: no constituye reserva ni permiso para mover el robot.'}


def tomar_muestras(preparacion, timeout=12.0):
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        from nav_msgs.msg import Odometry
    except ImportError as e:
        raise PrecheckError('ROS 2 Jazzy no disponible: ejecutar source /opt/ros/jazzy/setup.bash') from e
    if not rclpy.ok(): rclpy.init()
    class Monitor(Node):
        def __init__(self):
            super().__init__('precheck_pasivo_salida_n0_dfs')
            self.ods=[]; self.scans=[]
            self.create_subscription(Odometry,'/odom',self.odom,qos_profile_sensor_data)
            self.create_subscription(LaserScan,'/scan',self.scan,qos_profile_sensor_data)
        def odom(self,msg):
            q=msg.pose.pose.orientation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            p=msg.pose.pose.position
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            self.ods.append({'marca':stamp,'x':p.x,'y':p.y,'yaw':yaw,
                             'v':msg.twist.twist.linear.x,'w':msg.twist.twist.angular.z})
            self.ods=self.ods[-10:]
        def scan(self,msg):
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            indices=[i for i in range(len(msg.ranges)) if abs(wrap(msg.angle_min+i*msg.angle_increment))<=math.radians(12)]
            self.scans.append({'marca':stamp,'frontal':[float(msg.ranges[i]) for i in indices],
                               'range_max':float(msg.range_max)})
            self.scans=self.scans[-10:]
    node=Monitor()
    try:
        inicio=time.monotonic()
        while time.monotonic()-inicio < timeout:
            rclpy.spin_once(node,timeout_sec=.1)
            if len(node.ods)>=5 and len(node.scans)>=5:
                # Consultar inmediatamente tras recibir las lecturas.
                pubs=len(node.get_publishers_info_by_topic('/cmd_vel'))
                suscriptores=node.get_subscriptions_info_by_topic('/cmd_vel')
                if len(suscriptores) != 1 or suscriptores[0].node_name != 'ros_gz_bridge':
                    raise PrecheckError('El puente exclusivo ros_gz_bridge de /cmd_vel no está disponible')
                return evaluar(preparacion,node.ods[-5:],node.scans[-5:],pubs)
        raise PrecheckError('Tiempo excedido: /odom o /scan sin cinco mensajes')
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--ensayo',type=Path,required=True)
    p.add_argument('--decision',type=Path,required=True)
    p.add_argument('--salida',type=Path,required=True)
    p.add_argument('--max-segundos',type=float,default=12)
    args=p.parse_args(argv)
    try:
        if not finite(args.max_segundos) or args.max_segundos<=0: raise PrecheckError('Timeout inválido')
        contexto=validar_documentos(args.ensayo,args.decision)
        resultado=tomar_muestras(contexto,args.max_segundos)
        args.salida.parent.mkdir(parents=True,exist_ok=True)
        with args.salida.open('x',encoding='utf-8') as f:
            json.dump(resultado,f,indent=2,ensure_ascii=False);f.write('\n')
        print(json.dumps(resultado,indent=2,ensure_ascii=False))
        return 0
    except (OSError,ValueError,KeyError,TypeError) as e:
        p.exit(1,f'PRECHECK N0 RECHAZADO: {e}\n')

if __name__=='__main__':
    raise SystemExit(main())
