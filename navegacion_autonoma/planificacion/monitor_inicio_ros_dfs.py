#!/usr/bin/env python3
"""Monitor PASIVO del inicio S: /scan + /odom -> JSON, sin publicar /cmd_vel."""
import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from evidencia_inicio_dfs import MuestraOdom, ValidadorInicio

class MonitorInicio(Node):
    def __init__(self, sesion):
        super().__init__('monitor_inicio_ros_dfs')
        self.validador=ValidadorInicio(sesion_odom=sesion)
        self.error=None
        self.create_subscription(LaserScan,'/scan',self.scan,10)
        self.create_subscription(Odometry,'/odom',self.odom,10)

    def scan(self,msg):
        try:
            self.validador.registrar_scan(tiempo=time.monotonic(),ranges=msg.ranges,
                angle_min=msg.angle_min,angle_increment=msg.angle_increment,
                range_min=msg.range_min,range_max=msg.range_max)
        except (ValueError,TypeError) as exc:
            self.error=f'LiDAR inválido: {exc}'

    def odom(self,msg):
        try:
            q=msg.pose.pose.orientation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            p=msg.pose.pose.position
            v=msg.twist.twist
            self.validador.registrar_odom(MuestraOdom(time.monotonic(),p.x,p.y,yaw,
                                               v.linear.x,v.angular.z))
        except (ValueError,TypeError) as exc:
            self.error=f'Odometría inválida: {exc}'

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--sesion-odom',required=True)
    ap.add_argument('--salida',default='resultados_dfs_ejemplo/inicio_S.json')
    ap.add_argument('--max-segundos',type=float,default=20.)
    args=ap.parse_args()
    if not math.isfinite(args.max_segundos) or args.max_segundos<=0:
        ap.error('max-segundos debe ser positivo')
    rclpy.init()
    nodo=MonitorInicio(args.sesion_odom)
    inicio=time.monotonic()
    resultado=None
    try:
        nodo.get_logger().info('MONITOR PASIVO INICIO S: mantener el robot detenido')
        while rclpy.ok():
            rclpy.spin_once(nodo,timeout_sec=.1)
            resultado=nodo.validador.resultado(time.monotonic())
            if resultado['estado']=='inicio_validado' or nodo.error:
                break
            if time.monotonic()-inicio>=args.max_segundos:
                break
    except KeyboardInterrupt:
        pass
    finally:
        resultado=nodo.validador.resultado(time.monotonic())
        if nodo.error:
            resultado['estado']='error_validacion'
            resultado['motivo']=nodo.error
        elif resultado['estado']!='inicio_validado':
            resultado['estado']='incompleto'
            resultado['motivo']='No se verificó reposo y geometría local de la entrada dentro del plazo'
        ruta=Path(args.salida)
        ruta.parent.mkdir(parents=True,exist_ok=True)
        ruta.write_text(json.dumps(resultado,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        print('EVIDENCIA INICIO S:',ruta,'\n'+json.dumps(resultado,ensure_ascii=False,indent=2))
        nodo.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__':
    main()
