#!/usr/bin/env python3
"""Fase 4.4: entrar a un ramal del cruce + y recuperar su centrado.

Reutiliza sin alterar GiroCruce (fase 4.3) y la geometría LiDAR comprobada
para la recuperación de T. No sigue hasta el muro final.
Por defecto es diagnóstico pasivo: solo --mover habilita /cmd_vel.
"""
import argparse
import math
import statistics
import time
from collections import deque

import rclpy
from giro_cruce_cuatro_direcciones import GiroCruce, REPOSO, MAX_EDAD
from aproximacion_cruce_cuatro_direcciones import xy, wrap, obstaculo_cercano
from soporte_integracion.geometria_cruce import yaw_odom, frontal
from soporte_integracion.recuperacion_pasillo_l_v2 import (
    recta_pared_derecha, recta_pared_izquierda, paredes_compatibles,
)
from geometria_l import velocidad_angular

# Umbrales conservadores de la recuperación T, ajustados solo para
# autorizar un tramo limitado sin paredes en este escenario de ensayo.
V_ENTRADA = 0.013
V_RECUP = 0.025
V_PRECAUCION = 0.013
MAX_W = 0.20
MAX_ENTRADA_SIN_PAREDES = 0.78
MAX_AVANCE = 1.08
MAX_TIEMPO_RECUP = 85.0
MAX_LATERAL_ODOM = 0.065
MAX_ANGULAR_ODOM = math.radians(8)
FRENTE_MINIMO = 0.45
N_CONFIRMAR_PAREDES = 5
N_ESTABLE = 5
AVANCE_DESPUES_PAREDES = 0.15
TOL_LATERAL = 0.012
TOL_ANGULAR = math.radians(2)
MAX_LATERAL_LIDAR = 0.14
MAX_ANGULAR_LIDAR = math.radians(15)
MAX_DIF_ANGULAR = math.radians(10)
TOL_COHERENCIA = math.radians(5)
# Corrección 4.6.1: la pérdida TRANSITORIA de la pared derecha provoca
# reposo inmediato y reconfirmación, nunca avance a ciegas.
MAX_PAUSA_REFERENCIA = 4.0      # s; límite absoluto, no se renueva
N_RECONFIRMAR_REFERENCIA = 3   # barridos LiDAR nuevos consecutivos
MAX_DERIVA_EN_PAUSA = 0.025    # m; umbral independiente del ancho
V_REPOSO_PAUSA = 0.005         # m/s
W_REPOSO_PAUSA = 0.02          # rad/s


def avance_lateral(p0,p1,yaw):
    dx,dy = p1[0]-p0[0],p1[1]-p0[1]
    return dx*math.cos(yaw)+dy*math.sin(yaw), -dx*math.sin(yaw)+dy*math.cos(yaw)


def angular_mean(angles):
    return math.atan2(statistics.mean(math.sin(a) for a in angles),
                      statistics.mean(math.cos(a) for a in angles))


class RecuperacionCruce(GiroCruce):
    def __init__(self, mover, direccion):
        # Pasar "giro" al controlador 4.3 conserva su secuencia de reposo;
        # la opción frente termina el reposo en PARADA_CENTRO.
        super().__init__(mover=mover,hasta='giro',direccion=direccion)
        self.ancho_ramal = None
        self.entrada_xy = None
        self.entrada_yaw = None
        self.entrada_t = None
        self.entrada_scan = -1
        self.paredes_yaw = deque(maxlen=N_CONFIRMAR_PAREDES)
        self.paredes_pares = deque(maxlen=N_CONFIRMAR_PAREDES)
        self.paredes_inicio_avance = None
        self.racha_paredes = 0
        self.ultimo_scan_estable = -1
        self.estables = 0
        self.alertas = 0
        self.reposo_recup = None
        self.ultima_distancia = 0.0
        self.pausa_inicio = None
        self.pausa_xy = None
        self.pausa_scan_id = -1
        self.pausa_confirmadas = 0
        self.get_logger().info('FASE 4.4: entrada y recuperacion; ramal='+direccion+
            '; parada ANTES de la pared final')

    def terminar(self,msg):
        # La clase 4.3 termina al validar la rotación (o en PARADA_CENTRO
        # si se pidió frente). Aprovechamos ese punto sin modificar 4.3.
        if self.estado=='PARADA_POST_GIRO' or (self.estado=='PARADA_CENTRO' and self.direccion=='frente'):
            self.publicar()
            self.ancho_ramal = self.ancho_congelado
            if self.ancho_ramal is None or not (0.55<=self.ancho_ramal<=1.0):
                self.fallar('Ancho del pasillo no confirmado');return
            self.entrada_xy=xy(self.odom)
            self.entrada_yaw=yaw_odom(self.odom)
            self.entrada_t=time.monotonic()
            self.entrada_scan=self.scan_id
            self.paredes_yaw.clear()
            self.paredes_pares.clear()
            self.paredes_inicio_avance=None
            self.racha_paredes=0
            self.estables=0
            self.alertas=0
            self.pausa_inicio=None
            self.pausa_xy=None
            self.pausa_confirmadas=0
            self.set_estado('ENTRAR_RAMAL','Rumbo nuevo fijado; odometría temporal y LiDAR supervisados')
            return
        return super().terminar(msg)

    def verificar_recuperacion(self):
        now=time.monotonic()
        if self.odom is None or self.scan is None or self.last_scan is None or self.last_odom is None:
            self.fallar('LiDAR u odometria ausentes');return None
        if now-self.last_scan>MAX_EDAD or now-self.last_odom>MAX_EDAD:
            self.fallar('LiDAR u odometria obsoletos');return None
        if self.publicador_externo():
            self.fallar('Otro publicador /cmd_vel activo');return None
        if now-self.entrada_t>MAX_TIEMPO_RECUP:
            self.fallar('Tiempo maximo de entrada/recuperacion excedido');return None
        avance,lat=avance_lateral(self.entrada_xy,xy(self.odom),self.entrada_yaw)
        self.ultima_distancia=avance
        if avance < -.025 or avance>MAX_AVANCE:
            self.fallar('Limite odometrico de avance excedido');return None
        if abs(lat)>MAX_LATERAL_ODOM:
            self.fallar('Desviacion lateral odometrica excesiva');return None
        error=wrap(yaw_odom(self.odom)-self.entrada_yaw)
        if abs(error)>MAX_ANGULAR_ODOM:
            self.fallar('Error angular odometrico excesivo');return None
        f=frontal(self.scan)
        if f is None or (math.isfinite(f) and f<=FRENTE_MINIMO):
            self.fallar('Frente no interpretable o pared cercana');return None
        cercano=obstaculo_cercano(self.scan)
        if cercano is None or cercano<=0.20:
            self.fallar('No hay espacio LiDAR lateral seguro');return None
        return avance,lat,error

    def iniciar_pausa_referencia(self, motivo):
        """Parada preventiva: no flexibiliza ni el ajuste ni los límites."""
        self.publicar()  # orden de velocidad lineal y angular cero
        self.pausa_inicio = time.monotonic()
        self.pausa_xy = xy(self.odom)
        self.pausa_scan_id = self.scan_id
        self.pausa_confirmadas = 0
        self.estables = 0
        self.racha_paredes = 0
        self.alertas = 0
        self.paredes_pares.clear()
        self.set_estado('PAUSA_REFERENCIA_RECUP',
            motivo+'; velocidad=0; esperando LiDAR bilateral nuevo')

    def controlar_pausa_referencia(self):
        """Solo permite reanudar tras lecturas nuevas, seguras y consecutivas."""
        self.publicar()
        vals = self.verificar_recuperacion()  # temporización, obstáculos, odom, LiDAR
        if vals is None:
            return
        now = time.monotonic()
        if now-self.pausa_inicio > MAX_PAUSA_REFERENCIA:
            self.fallar('Pared lateral no recuperada dentro de la pausa segura')
            return
        desplazamiento = math.hypot(xy(self.odom)[0]-self.pausa_xy[0],
                                   xy(self.odom)[1]-self.pausa_xy[1])
        if desplazamiento > MAX_DERIVA_EN_PAUSA:
            self.fallar('Desplazamiento excesivo mientras el robot estaba detenido')
            return
        # Solo observaciones NUEVAS: callbacks de control repetidos no acumulan confianza.
        if self.scan_id != self.pausa_scan_id:
            self.pausa_scan_id = self.scan_id
            dr = recta_pared_derecha(self.scan)
            dl = recta_pared_izquierda(self.scan)
            compatible = paredes_compatibles(dr,dl,self.ancho_ramal)
            valido = False
            if compatible:
                ey = (dl[0]-dr[0])/2
                et = dr[1]
                dif = abs(wrap(et-vals[2]))
                valido = (abs(ey)<=MAX_LATERAL_LIDAR and
                          abs(et)<=MAX_ANGULAR_LIDAR and dif<=MAX_DIF_ANGULAR)
            self.pausa_confirmadas = self.pausa_confirmadas+1 if valido else 0
        if self.pausa_confirmadas < N_RECONFIRMAR_REFERENCIA:
            return
        tw = self.odom.twist.twist
        if abs(tw.linear.x)>V_REPOSO_PAUSA or abs(tw.angular.z)>W_REPOSO_PAUSA:
            return  # seguir ordenando cero hasta confirmar reposo real
        # Mantener la distancia a la pared y las limitaciones originales.
        self.paredes_pares.clear()
        self.racha_paredes = 0
        self.estables = 0
        self.alertas = 0
        self.ultimo_scan_estable = self.scan_id
        self.entrada_scan = self.scan_id
        self.pausa_inicio = None
        self.set_estado('RECUPERACION',
            f'Paredes reconfirmadas en {N_RECONFIRMAR_REFERENCIA} barridos nuevos; '
            'se reanuda control LiDAR conservador')

    def control(self):
        if self.estado not in ('ENTRAR_RAMAL','RECUPERACION','PARADA_RECUPERACION',
                               'PAUSA_REFERENCIA_RECUP'):
            return super().control()
        if self.terminado:
            self.publicar();return
        values=self.verificar_recuperacion()
        if values is None:return
        avance,lat,error=values
        now=time.monotonic()
        if self.estado=='PAUSA_REFERENCIA_RECUP':
            self.controlar_pausa_referencia()
            return
        if self.estado=='ENTRAR_RAMAL':
            if avance>MAX_ENTRADA_SIN_PAREDES:
                self.fallar('Paredes nuevas no confirmadas dentro del tramo odometrico');return
            if self.scan_id!=self.entrada_scan:
                self.entrada_scan=self.scan_id
                dr=recta_pared_derecha(self.scan)
                dl=recta_pared_izquierda(self.scan)
                if paredes_compatibles(dr,dl,self.ancho_ramal):
                    # dr[1] estima desviación angular del robot al pasillo.
                    self.paredes_yaw.append(wrap(yaw_odom(self.odom)-dr[1]))
                else:
                    self.paredes_yaw.clear()
            if len(self.paredes_yaw)==N_CONFIRMAR_PAREDES:
                yaw_lidar=angular_mean(self.paredes_yaw)
                if abs(wrap(yaw_lidar-self.entrada_yaw))>math.radians(8):
                    self.fallar('Rumbo de nuevas paredes incompatible con odometria');return
                self.paredes_inicio_avance=avance
                self.entrada_scan=self.scan_id
                self.ultimo_scan_estable=self.scan_id
                self.paredes_pares.clear()
                self.racha_paredes=0
                self.estables=0
                self.set_estado('RECUPERACION',f'Paredes confirmadas tras {avance:.3f} m de avance')
                self.publicar();return
            w=max(-.10,min(.10,-1.5*error-.9*lat))
            self.publicar(V_ENTRADA,w)
            self.registrar(f'ENTRAR_RAMAL {self.direccion}; avance={avance:.3f}',avance)
            return
        if self.estado=='RECUPERACION':
            dr=recta_pared_derecha(self.scan)
            dl=recta_pared_izquierda(self.scan)
            compatible=paredes_compatibles(dr,dl,self.ancho_ramal)
            if self.scan_id!=self.entrada_scan:
                self.entrada_scan=self.scan_id
                if compatible:
                    self.racha_paredes+=1
                    self.paredes_pares.append((dl[0],dr[0]))
                else:
                    self.racha_paredes=0
                    self.paredes_pares.clear()
            if dr is None:
                self.iniciar_pausa_referencia('Pared derecha no confiable en recuperacion')
                return
            if compatible and len(self.paredes_pares)==N_CONFIRMAR_PAREDES:
                dI=statistics.median(x[0] for x in self.paredes_pares)
                dD=statistics.median(x[1] for x in self.paredes_pares)
                ey=(dI-dD)/2
                modo='dos_paredes'
            else:
                ey=self.ancho_ramal/2-dr[0]
                modo='derecha'
            et=dr[1]
            if abs(ey)>MAX_LATERAL_LIDAR or abs(et)>MAX_ANGULAR_LIDAR:
                self.fallar('Error lateral/angular del nuevo pasillo excesivo');return
            diferencia=abs(wrap(et-error))
            if diferencia>MAX_DIF_ANGULAR:
                self.fallar('LiDAR y odometria no coinciden en orientacion');return
            if self.scan_id!=self.ultimo_scan_estable:
                self.ultimo_scan_estable=self.scan_id
                estable=(abs(ey)<=TOL_LATERAL and abs(et)<=TOL_ANGULAR and
                         diferencia<=TOL_COHERENCIA)
                self.estables=self.estables+1 if estable else 0
                self.alertas=self.alertas+1 if diferencia>TOL_COHERENCIA else 0
            if self.alertas>=3:
                self.fallar('Incoherencia angular persistente');return
            if (avance-self.paredes_inicio_avance>=AVANCE_DESPUES_PAREDES and
                    self.estables>=N_ESTABLE):
                self.publicar()
                self.reposo_recup=now
                self.set_estado('PARADA_RECUPERACION',
                    f'Avance={avance:.3f} m; {self.estables} barridos estables; {modo}')
                return
            _,w=velocidad_angular(ey,et)
            self.publicar(V_RECUP if diferencia<=TOL_COHERENCIA else V_PRECAUCION,
                         max(-MAX_W,min(MAX_W,w)))
            self.registrar(f'RECUPERACION {modo}; estables={self.estables}/5; '
                           f'ey={ey:+.4f}; et={math.degrees(et):+.2f}°; avance={avance:.3f}',avance)
            return
        if self.estado=='PARADA_RECUPERACION':
            self.publicar()
            if now-self.reposo_recup<REPOSO:return
            tw=self.odom.twist.twist
            if abs(tw.linear.x)>0.005 or abs(tw.angular.z)>0.02:
                self.fallar('Robot no quedo en reposo tras la recuperacion');return
            super().terminar(f'Recuperacion {self.direccion} confirmada: '
                f'{self.estables} barridos estables; avance={avance:.3f} m; '
                'SIN avance hasta pared final.')


def main():
    p=argparse.ArgumentParser(description='Fase 4.4: recuperar centrado tras cruce +')
    g=p.add_mutually_exclusive_group()
    g.add_argument('--mover',action='store_true',help='Habilitar movimiento')
    g.add_argument('--diagnostico',action='store_true',help='No publicar comandos (por defecto)')
    p.add_argument('--direccion',choices=('izquierda','derecha','frente'),default='izquierda')
    a=p.parse_args()
    rclpy.init()
    n=RecuperacionCruce(mover=a.mover,direccion=a.direccion)
    try:
        while rclpy.ok() and not n.terminado:rclpy.spin_once(n,timeout_sec=.1)
    except KeyboardInterrupt:
        n.get_logger().warning('Ensayo interrumpido; comando cero')
    finally:
        n.cerrar();n.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
