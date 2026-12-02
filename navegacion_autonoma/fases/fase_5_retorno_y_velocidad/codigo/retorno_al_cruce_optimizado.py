#!/usr/bin/env python3
"""Fase 5.3: retorno al cruce con aproximaciones de velocidad adaptativa.

No modifica los controladores ya validados. Usa el detector de bordes del
cruce en sentido inverso y odometria proyectada cuando desaparecen paredes.
Solo --mover habilita el movimiento en Gazebo.
"""
import argparse
import math
import statistics
import time
from collections import deque

import rclpy
import aproximacion_cruce_cuatro_direcciones as aproximacion_base
from giro_retorno_180_cruce import GiroRetorno180
from aproximacion_cruce_cuatro_direcciones import (
    xy, wrap, proyectar, lateral, obstaculo_cercano, OFFSET_LIDAR_X,
)
from soporte_integracion.geometria_cruce import (
    yaw_odom, referencia_lateral, borde_proximo, proyectar_borde_en_odom, frontal,
)
from soporte_integracion.recuperacion_pasillo_l_v2 import (
    recta_pared_derecha, recta_pared_izquierda, paredes_compatibles,
)
from geometria_l import velocidad_angular

MAX_RETORNO = 4.20
MAX_TIEMPO_RETORNO = 165.0
MAX_LATERAL = 0.10
MAX_YAW = math.radians(8.0)
N_CONFIRMAR = 5
TOL_BORDES = 0.08
TOL_ESTABILIDAD = 0.05
TOL_PARADA_CENTRO = 0.025
V_NORMAL = 0.040
V_RAPIDA = 0.060
V_APROX = 0.020
V_CERCA = 0.012
N_RAPIDA = 5
MAX_ERROR_FAST = 0.012
MAX_ANG_FAST = math.radians(2.0)
PREAVISO_BORDE = 0.0
# Umbrales experimentales conservadores: antes de aproximarse a 0.55 m
# puede aprovecharse la recta con paredes fiables. No aumentar cerca del centro.
DIST_CAMBIO_RAPIDA = 0.55
DIST_CAMBIO_NORMAL = 0.35
N_PAREDES_APROX = 5


def velocidad_aproximacion(restante, paredes_confiables, confirmaciones, velocidad_objetivo):
    """Consigna longitudinal (m/s) para una meta geometrica ya confirmada.

    En zona abierta (sin ambas paredes) se limita siempre a 0.020 m/s.
    No modifica los umbrales de paro ni evita las comprobaciones de seguridad.
    """
    if restante <= 0.16:
        return V_CERCA, 'cerca'
    if not paredes_confiables:
        return V_APROX, 'odometria_temporal'
    if restante <= DIST_CAMBIO_NORMAL:
        return V_APROX, 'aproximacion'
    if restante <= DIST_CAMBIO_RAPIDA:
        return V_NORMAL, 'normal'
    if (velocidad_objetivo >= V_RAPIDA - 1e-6 and
            confirmaciones >= N_PAREDES_APROX):
        return V_RAPIDA, 'rapido'
    return V_NORMAL, 'normal'


class RetornoAlCruce(GiroRetorno180):
    def __init__(self, mover, direccion, velocidad_recta, sentido):
        super().__init__(mover, direccion, velocidad_recta, sentido)
        self.yaw_retorno = None
        self.xy_retorno = None
        self.t_retorno = None
        self.ref_lateral = None
        self.bordes_retorno_i = deque(maxlen=N_CONFIRMAR)
        self.bordes_retorno_d = deque(maxlen=N_CONFIRMAR)
        self.racha_retorno = 0
        self.objetivo_retorno = None
        self.ultimo_barrido_retorno = -1
        self.racha_velocidad = 0
        self.pares_retorno = deque(maxlen=5)
        self.perdida_s = None
        self.t_parada_regreso = None
        self.ultimo_perfil = None
        self.preaviso_borde = False
        self.tiempo_inicio_prueba = time.monotonic()
        self.racha_paredes_ida = 0
        self.ultimo_scan_paredes_ida = -1
        self.racha_paredes_regreso = 0
        self.ultimo_scan_paredes_regreso = -1
        # La clase base usa un limite total de 430 segundos, suficiente
        # para este ensayo; aqui tambien se limita el segmento de regreso.
        self.get_logger().info('FASE 5.3: aproximacion optimizada al centro; '
                               'v=0.060 solo con 5 barridos de paredes fiables y '
                               'restante>0.55 m; frenado progresivo')

    def terminar(self, msg):
        if self.estado == 'PARADA_POST_180':
            self.publicar()
            self.yaw_retorno = yaw_odom(self.odom)
            self.xy_retorno = xy(self.odom)
            self.t_retorno = time.monotonic()
            self.ref_lateral = lateral(self.xy_retorno, self.yaw_retorno)
            self.bordes_retorno_i.clear()
            self.bordes_retorno_d.clear()
            self.racha_retorno = 0
            self.racha_velocidad = 0
            self.pares_retorno.clear()
            self.perdida_s = None
            self.objetivo_retorno = None
            self.ultimo_barrido_retorno = self.scan_id
            self.set_estado('RETORNO_BUSCAR_CRUCE',
                'Giro de 180 validado; regresar y reconocer bordes del cruce')
            return
        return super().terminar(msg)

    def validar_retorno(self):
        now = time.monotonic()
        if self.scan is None or self.odom is None or self.last_scan is None or self.last_odom is None:
            self.fallar('Retorno: faltan LiDAR u odometria'); return None
        if now-self.last_scan > .8 or now-self.last_odom > .8:
            self.fallar('Retorno: datos LiDAR/odom obsoletos'); return None
        if self.publicador_externo():
            self.fallar('Retorno: otro publicador /cmd_vel'); return None
        if now-self.t_retorno > MAX_TIEMPO_RETORNO:
            self.fallar('Retorno: tiempo maximo excedido'); return None
        avance = proyectar(xy(self.odom),self.yaw_retorno)-proyectar(self.xy_retorno,self.yaw_retorno)
        lat = lateral(xy(self.odom),self.yaw_retorno)-self.ref_lateral
        yaw_err = wrap(yaw_odom(self.odom)-self.yaw_retorno)
        if avance < -.025 or avance > MAX_RETORNO:
            self.fallar(f'Retorno: distancia recorrida fuera de limite ({avance:.3f} m)'); return None
        if abs(lat)>MAX_LATERAL or abs(yaw_err)>MAX_YAW:
            self.fallar('Retorno: desviacion lateral u orientacion excesiva'); return None
        f=frontal(self.scan)
        if f is None or (math.isfinite(f) and f < .45):
            self.fallar('Retorno: obstaculo frontal o lectura no interpretable');return None
        minimo=obstaculo_cercano(self.scan)
        if minimo is None or minimo <= .20:
            self.fallar('Retorno: obstaculo en zona de seguridad LiDAR');return None
        return avance,lat,yaw_err,f

    def actualizar_bordes(self):
        # Solo un voto por barrido NUEVO; nunca por iteracion del timer.
        if self.scan_id == self.ultimo_barrido_retorno: return
        self.ultimo_barrido_retorno = self.scan_id
        dI=referencia_lateral(self.scan,'izquierda')
        dD=referencia_lateral(self.scan,'derecha')
        bI=borde_proximo(self.scan,'izquierda',dI) if dI is not None else None
        bD=borde_proximo(self.scan,'derecha',dD) if dD is not None else None
        self.preaviso_borde = (bI is not None or bD is not None)
        if self.objetivo_retorno is not None: return
        M=self.ancho_congelado
        if M is None or not (0.55<=M<=1.0):
            self.fallar('Retorno: ancho previamente estimado no fiable');return
        if bI and bD:
            sI=proyectar_borde_en_odom(self.odom,self.yaw_retorno,OFFSET_LIDAR_X+bI[0])
            sD=proyectar_borde_en_odom(self.odom,self.yaw_retorno,OFFSET_LIDAR_X+bD[0])
            if abs(sI-sD)<=TOL_BORDES:
                self.bordes_retorno_i.append(sI)
                self.bordes_retorno_d.append(sD)
            else:
                self.bordes_retorno_i.clear();self.bordes_retorno_d.clear()
        else:
            self.bordes_retorno_i.clear();self.bordes_retorno_d.clear()
        if len(self.bordes_retorno_i)==N_CONFIRMAR:
            if (max(self.bordes_retorno_i)-min(self.bordes_retorno_i)<=TOL_ESTABILIDAD and
                max(self.bordes_retorno_d)-min(self.bordes_retorno_d)<=TOL_ESTABILIDAD):
                self.racha_retorno+=1
            else:self.racha_retorno=0
            if self.racha_retorno>=5:
                bi=statistics.median(self.bordes_retorno_i)
                bd=statistics.median(self.bordes_retorno_d)
                centro=(bi+bd)/2+M/2
                restante=centro-proyectar(xy(self.odom),self.yaw_retorno)
                if not (.30<=restante<=1.75):
                    self.fallar(f'Retorno: centro incompatible con posicion: {restante:.3f} m');return
                self.objetivo_retorno=centro
                self.set_estado('RETORNO_APROXIMAR',
                    f'Bordes compatibles; centro={centro:.3f} (odom local); faltante={restante:.3f} m')

    def control(self):
        if self.estado not in ('RETORNO_BUSCAR_CRUCE','RETORNO_APROXIMAR','RETORNO_PARADA_CENTRO'):
            # Solo en BUSCAR_CRUCE inicial: aplicar perfil de 0.060 cuando hay
            # dos paredes y ausencia de bordes, sin modificar el codigo validado.
            if self.estado == 'BUSCAR_CRUCE':
                es_paredes=(self.dI is not None and self.dD is not None and self.ey is not None)
                bordes=(self.scan is not None and es_paredes and
                    (borde_proximo(self.scan,'izquierda',self.dI) is not None or
                     borde_proximo(self.scan,'derecha',self.dD) is not None))
                apto=(es_paredes and abs(self.ey)<.012 and not bordes and
                    self.velocidad_recta==.06 and self.racha==0)
                aproximacion_base.V_BUSCAR = .06 if apto else .04
            else:
                aproximacion_base.V_BUSCAR = .04
            # La aproximacion original usa V_APROX global; modificarla solo
            # para esta instancia de prueba sin tocar los modulos originales.
            # El control base sigue verificando /scan, /odom, obstaculos,
            # errores de orientacion y la parada a 2.5 cm del centro.
            aproximacion_base.V_APROX = V_APROX
            if self.estado == 'APROXIMAR' and self.objetivo is not None and self.odom is not None:
                restante = self.objetivo - proyectar(xy(self.odom), self.yaw_ref)
                paredes=(self.dI is not None and self.dD is not None and
                         self.ey is not None and abs(self.ey) < MAX_ERROR_FAST and
                         abs(wrap(yaw_odom(self.odom)-self.yaw_ref)) < MAX_ANG_FAST and
                         self.last_scan is not None and
                         time.monotonic()-self.last_scan < .35)
                if self.scan_id != self.ultimo_scan_paredes_ida:
                    self.ultimo_scan_paredes_ida=self.scan_id
                    self.racha_paredes_ida=self.racha_paredes_ida+1 if paredes else 0
                v,_=velocidad_aproximacion(restante,paredes,
                    self.racha_paredes_ida,self.velocidad_recta)
                # Cuando restante<=.16, base ya ordena V_CERCA.
                aproximacion_base.V_APROX=v
            else:
                self.racha_paredes_ida=0
            return super().control()
        if self.terminado:
            self.publicar();return
        # No publicar (0, 0) antes de cada orden de movimiento.
        # El retorno publicara una unica consigna v,w por ciclo.
        # Los errores siguen ordenando parada mediante self.fallar().
        valores=self.validar_retorno()
        if valores is None:return
        avance,lat,yaw_err,f=valores
        now=time.monotonic()
        if self.estado == 'RETORNO_PARADA_CENTRO':
            if now-self.t_parada_regreso<.8:return
            tw=self.odom.twist.twist
            if abs(tw.linear.x)>.005 or abs(tw.angular.z)>.020:
                self.fallar('Retorno: no esta inmovil en el centro');return
            restante=self.objetivo_retorno-proyectar(xy(self.odom),self.yaw_retorno)
            if abs(restante)>.05:
                self.fallar('Retorno: pose vario despues de detenerse');return
            super().terminar(f'Fase 5.2: regreso al centro del cruce completado; '
                f'avance retorno={avance:.3f} m; restante={restante:.3f} m; '
                f'rumbo={math.degrees(yaw_err):+.2f} grados; SIN seleccionar otro ramal')
            return
        self.actualizar_bordes()
        if self.terminado:return
        dr=recta_pared_derecha(self.scan)
        dl=recta_pared_izquierda(self.scan)
        M=self.ancho_congelado
        compatible=paredes_compatibles(dr,dl,M) if dr is not None else False
        if self.estado == 'RETORNO_BUSCAR_CRUCE':
            if dr is None:
                self.fallar('Retorno: pared derecha perdida antes de detectar el cruce');return
            if self.scan_id != getattr(self,'_scan_pares_retorno',-1):
                self._scan_pares_retorno=self.scan_id
                if compatible:self.pares_retorno.append((dl[0],dr[0]))
                else:self.pares_retorno.clear()
            if compatible and len(self.pares_retorno)==5:
                ey=(statistics.median(x[0] for x in self.pares_retorno)-statistics.median(x[1] for x in self.pares_retorno))/2
            else:ey=M/2-dr[0]
            et=dr[1]
            if abs(ey)>.065 or abs(et)>math.radians(8):
                self.fallar('Retorno: error de centrado/orientacion excesivo');return
            _,w=velocidad_angular(ey,et)
            # Durante una deteccion de borde, bajar de inmediato a 0.04.
            apto=(compatible and len(self.pares_retorno)==5 and
                 abs(ey)<MAX_ERROR_FAST and abs(et)<MAX_ANG_FAST and
                 abs(yaw_err)<math.radians(3) and not self.preaviso_borde and
                 (math.isinf(f) or f>1.0))
            if self.scan_id != getattr(self,'_scan_velocidad_retorno',-1):
                self._scan_velocidad_retorno=self.scan_id
                self.racha_velocidad=self.racha_velocidad+1 if apto else 0
            v=self.velocidad_recta if apto and self.racha_velocidad>=N_RAPIDA else V_NORMAL
            self.publicar(v,max(-.2,min(.2,w)))
            self.registrar(f'RETORNO_BUSCAR_CRUCE; avance={avance:.3f}; '
                           f'perfil={"rapido" if v==.06 else "normal"}; '
                           f'ey={ey:+.4f}; et={math.degrees(et):+.2f}',avance)
            return
        if self.estado == 'RETORNO_APROXIMAR':
            restante=self.objetivo_retorno-proyectar(xy(self.odom),self.yaw_retorno)
            if restante<=TOL_PARADA_CENTRO:
                self.publicar()
                self.t_parada_regreso=now
                self.set_estado('RETORNO_PARADA_CENTRO',f'Faltante={restante:.3f} m')
                return
            if restante<-.025:
                self.fallar('Retorno: sobrepaso centro sin detenerse');return
            if dr is not None and dl is not None and compatible:
                ey=(dl[0]-dr[0])/2
                self.perdida_s=None
            else:
                if self.perdida_s is None:self.perdida_s=proyectar(xy(self.odom),self.yaw_retorno)
                if proyectar(xy(self.odom),self.yaw_retorno)-self.perdida_s>.60:
                    self.fallar('Retorno: recorrido excesivo sin paredes');return
                ey=-lat
            if abs(ey)>.065:
                self.fallar('Retorno: desviacion lateral hacia centro excesiva');return
            w=max(-.20,min(.20,2.0*ey-1.3*yaw_err))
            if abs(ey)<.005 and abs(yaw_err)<math.radians(.5):w=0.0
            paredes_seguras=(compatible and dr is not None and dl is not None and
                abs(ey)<MAX_ERROR_FAST and abs(yaw_err)<MAX_ANG_FAST and
                abs(dr[1])<MAX_ANG_FAST and
                self.last_scan is not None and now-self.last_scan < .35)
            if self.scan_id != self.ultimo_scan_paredes_regreso:
                self.ultimo_scan_paredes_regreso=self.scan_id
                self.racha_paredes_regreso=(self.racha_paredes_regreso+1
                    if paredes_seguras else 0)
            v,perfil=velocidad_aproximacion(restante,paredes_seguras,
                self.racha_paredes_regreso,self.velocidad_recta)
            self.publicar(v,w)
            self.registrar(f'RETORNO_APROXIMAR; avance={avance:.3f}; faltante={restante:.3f}; '
                f'modo={"paredes" if compatible else "odom_temporal"}; perfil={perfil}',restante)


def main():
    p=argparse.ArgumentParser(description='Fase 5.3: visita y vuelta con aproximacion adaptativa')
    grupo=p.add_mutually_exclusive_group()
    grupo.add_argument('--mover',action='store_true',help='Autoriza /cmd_vel en Gazebo')
    grupo.add_argument('--diagnostico',action='store_true',help='No mover; default')
    p.add_argument('--direccion',choices=['izquierda','derecha','frente'],default='izquierda')
    p.add_argument('--sentido-retorno',choices=['izquierda','derecha'],default='izquierda')
    p.add_argument('--velocidad-recta',type=float,choices=(0.04,0.06),default=.06)
    a=p.parse_args()
    rclpy.init()
    nodo=RetornoAlCruce(a.mover,a.direccion,a.velocidad_recta,a.sentido_retorno)
    try:
        while rclpy.ok() and not nodo.terminado:
            rclpy.spin_once(nodo,timeout_sec=.1)
    except KeyboardInterrupt:
        nodo.get_logger().warning('Interrupcion: deteniendo robot')
    finally:
        nodo.cerrar();nodo.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
