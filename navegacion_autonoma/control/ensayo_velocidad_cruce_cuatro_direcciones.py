#!/usr/bin/env python3
"""Fase 4.6: perfil experimental de velocidad en ramales del cruce +.

Reutiliza sin editar los módulos de las fases 4.1–4.4.
--mover habilita movimiento SOLO en Gazebo con un puente TwistStamped.
Por defecto es diagnóstico pasivo (no publica /cmd_vel).
Los giros, aproximaciones y recuperación conservan los valores de 4.5.
El perfil 0.06 requiere 5 barridos laterales fiables para activarse.
La parada normal usa mediana de cinco barridos frontales; la de emergencia,
la observación frontal actual. No confundir "inf" con un fallo de sensor.
"""
import argparse
import math
import statistics
import time
from collections import deque

import rclpy
import aproximacion_cruce_cuatro_direcciones as aproximacion_base
from aproximacion_cruce_cuatro_direcciones import xy, wrap, obstaculo_cercano, OFFSET_LIDAR_X
from giro_cruce_cuatro_direcciones import REPOSO, MAX_EDAD
from recuperacion_cruce_cuatro_direcciones import RecuperacionCruce, avance_lateral
from soporte_integracion.geometria_cruce import frontal, yaw_odom
from soporte_integracion.recuperacion_pasillo_l_v2 import (
    recta_pared_derecha, recta_pared_izquierda, paredes_compatibles
)
from geometria_l import velocidad_angular

# Umbrales derivados de la fase 1 / L y reutilizados en la fase 3.5 T.
MARGEN_NORMAL = 0.060
MARGEN_EMERGENCIA = 0.015
HISTORIAL = 5
V_CRUCERO = 0.040
V_CRUCERO_RAPIDO = 0.060
# Solo se habilita la velocidad rapida con lecturas laterales estables.
N_BARRIDOS_VELOCIDAD_RAPIDA = 5
LIMITE_ERROR_LATERAL_RAPIDO = 0.012
LIMITE_ERROR_ANGULAR_RAPIDO = math.radians(2.0)
LIMITE_DISCREPANCIA_RAPIDO = math.radians(3.0)
DISTANCIA_ADICIONAL_RAPIDA = 0.25
V_APROX = 0.025
V_CERCA = 0.015
V_PRECAUCION = 0.013
MAX_OMEGA = 0.20
MAX_TIEMPO_SEGUIR = 175.0
MAX_DIST_SEGUIR = 4.20
MAX_DESVIO_LATERAL_ODOM = 0.15
MAX_ERROR_LATERAL = 0.14
MAX_ERROR_ANGULAR = math.radians(15)
MAX_ERROR_RUMBO_ODOM = math.radians(8)
MAX_DISCREPANCIA = math.radians(10)
TOL_COHERENCIA = math.radians(5)
REPOSO_FINAL = 0.8


def umbrales(ancho):
    if ancho is None or not (0.55 <= ancho <= 1.0):
        return None
    return (ancho/2 - OFFSET_LIDAR_X + MARGEN_NORMAL,
            ancho/2 - OFFSET_LIDAR_X + MARGEN_EMERGENCIA)


def decision_parada(frente, historial, ancho):
    """(parar, motivo, normal, emergencia): admite inf como sin retorno."""
    limites = umbrales(ancho)
    if limites is None or frente is None or math.isnan(frente) or frente <= 0:
        return False, 'dato_invalido', None, None
    normal, emergencia = limites
    if frente <= emergencia:
        return True, 'emergencia_inmediata', normal, emergencia
    finitos = [x for x in historial if x is not None and math.isfinite(x)]
    # Exigir 5 barridos NUEVOS finitos: no mezclar un inf con la mediana.
    if len(historial) >= HISTORIAL and len(finitos) == HISTORIAL:
        if statistics.median(finitos) <= normal:
            return True, 'umbral_mediano', normal, emergencia
    return False, 'continuar', normal, emergencia


class NavegacionCompletaCruce(RecuperacionCruce):
    def __init__(self, mover, direccion):
        # El límite original era para llegar al centro, no para un ramal largo.
        # Se aumenta solo el tiempo total de esta prueba, sin alterar seguridad.
        aproximacion_base.MAX_TIEMPO = 430.0
        super().__init__(mover=mover, direccion=direccion)
        self.frente_hist = deque(maxlen=HISTORIAL)
        self.frente_scan_id = -1
        self.pares_hist = deque(maxlen=5)
        self.pared_scan_id = -1
        self.alertas_seguir = 0
        self.alertas_scan_id = -1
        self.velocidad_recta = V_CRUCERO
        self.racha_rapido = 0
        self.ultimo_scan_rapido = -1
        self.t_inicio_seguir = None
        self.xy_inicio_seguir = None
        self.yaw_inicio_seguir = None
        self.t_parada_final = None
        self.causa_parada = None
        self.get_logger().info(
            'FASE 4.5: recorrido completo cruce +; direccion=' + direccion +
            '; meta=pared terminal; parada frontal con margen')

    def iniciar_seguimiento(self):
        self.publicar()
        self.t_inicio_seguir = time.monotonic()
        self.xy_inicio_seguir = xy(self.odom)
        self.yaw_inicio_seguir = self.entrada_yaw
        self.frente_hist.clear()
        self.pares_hist.clear()
        self.frente_scan_id = -1
        self.pared_scan_id = -1
        self.alertas_seguir = 0
        self.alertas_scan_id = -1
        self.racha_rapido = 0
        self.ultimo_scan_rapido = -1
        self.set_estado('SEGUIR_RAMAL',
            f'Recuperacion {self.direccion} confirmada; seguimiento final habilitado')

    def validar_seguimiento(self):
        ahora = time.monotonic()
        if self.scan is None or self.odom is None or self.last_scan is None or self.last_odom is None:
            self.fallar('Faltan /scan u /odom durante seguimiento'); return None
        if ahora-self.last_scan > MAX_EDAD or ahora-self.last_odom > MAX_EDAD:
            self.fallar('LiDAR u odometria obsoletos durante seguimiento'); return None
        if self.publicador_externo():
            self.fallar('Otro publicador /cmd_vel activo'); return None
        if ahora-self.t_inicio_seguir > MAX_TIEMPO_SEGUIR:
            self.fallar('Tiempo maximo de seguimiento excedido'); return None
        avance, lateral = avance_lateral(
            self.xy_inicio_seguir, xy(self.odom), self.yaw_inicio_seguir)
        if avance < -0.025 or avance > MAX_DIST_SEGUIR:
            self.fallar('Limite odometrico de seguimiento excedido'); return None
        if abs(lateral) > MAX_DESVIO_LATERAL_ODOM:
            self.fallar('Desviacion lateral acumulada excesiva'); return None
        f = frontal(self.scan)
        if f is None or math.isnan(f):
            self.fallar('Frente LiDAR invalido durante seguimiento'); return None
        if not math.isinf(f) and f <= 0:
            self.fallar('Frente LiDAR no fisico'); return None
        minimo = obstaculo_cercano(self.scan)
        if minimo is None or minimo <= 0.20:
            self.fallar('Obstaculo demasiado proximo'); return None
        return avance, lateral, f

    def control(self):
        if self.terminado:
            self.publicar(); return
        if self.estado == 'PARADA_RECUPERACION':
            self.publicar()
            v = self.verificar_recuperacion()
            if v is None: return
            if time.monotonic()-self.reposo_recup < REPOSO: return
            tw=self.odom.twist.twist
            if abs(tw.linear.x)>0.005 or abs(tw.angular.z)>0.02:
                self.fallar('Sin reposo tras recuperacion'); return
            if self.estables < 5 or self.paredes_inicio_avance is None:
                self.fallar('Recuperacion no confirmada'); return
            self.iniciar_seguimiento()
            return
        if self.estado == 'SEGUIR_RAMAL':
            validos = self.validar_seguimiento()
            if validos is None:return
            avance, lat, f = validos
            if self.scan_id != self.frente_scan_id:
                self.frente_scan_id = self.scan_id
                self.frente_hist.append(f)
            parar, motivo, normal, emergencia = decision_parada(
                f, self.frente_hist, self.ancho_ramal)
            if normal is None:
                self.fallar('Umbrales de parada invalidos'); return
            if parar:
                self.publicar()
                self.t_parada_final=time.monotonic()
                self.causa_parada=motivo
                self.set_estado('PARADA_FINAL_CRUCE',
                    f'{motivo}; frente={f:.3f}; umbral={normal:.3f}; emergencia={emergencia:.3f}')
                return
            # Igual que la fase T: lado derecho obligatorio, bilateral validado.
            dr=recta_pared_derecha(self.scan)
            dl=recta_pared_izquierda(self.scan)
            if dr is None:
                self.fallar('Pared derecha no confiable durante seguimiento final'); return
            compatible=paredes_compatibles(dr,dl,self.ancho_ramal)
            if self.scan_id != self.pared_scan_id:
                self.pared_scan_id=self.scan_id
                if compatible:
                    self.pares_hist.append((dl[0],dr[0]))
                else:
                    self.pares_hist.clear()
            if compatible and len(self.pares_hist)==5:
                dI=statistics.median(x[0] for x in self.pares_hist)
                dD=statistics.median(x[1] for x in self.pares_hist)
                ey=(dI-dD)/2
                modo='dos_paredes'
            else:
                ey=self.ancho_ramal/2-dr[0]
                modo='derecha'
            et=dr[1]
            error_odom=wrap(yaw_odom(self.odom)-self.yaw_inicio_seguir)
            discrepancia=abs(wrap(et-error_odom))
            if abs(ey)>MAX_ERROR_LATERAL or abs(et)>MAX_ERROR_ANGULAR or abs(error_odom)>MAX_ERROR_RUMBO_ODOM:
                self.fallar('Error lateral o angular excesivo'); return
            if discrepancia>MAX_DISCREPANCIA:
                self.fallar('LiDAR y odometria discrepan en orientacion'); return
            if self.scan_id != self.alertas_scan_id:
                self.alertas_scan_id = self.scan_id
                self.alertas_seguir = self.alertas_seguir+1 if discrepancia>TOL_COHERENCIA else 0
            if self.alertas_seguir>=3:
                self.fallar('Incoherencia angular persistente'); return
            _,w=velocidad_angular(ey,et)
            if math.isinf(f):
                v=V_CRUCERO
            else:
                delta=f-normal
                v=V_CERCA if delta<0.10 else V_APROX if delta<0.20 else V_CRUCERO
            if discrepancia>TOL_COHERENCIA:
                v=min(v,V_PRECAUCION)
            # Prueba de velocidad: SOLO seguimiento en pasillo, con 2 paredes
            # confiables y 5 barridos consecutivos aptos. Cerca de la pared
            # terminal la desaceleracion original tiene prioridad absoluta.
            apto_rapido = (
                modo == 'dos_paredes'
                and abs(ey) <= LIMITE_ERROR_LATERAL_RAPIDO
                and abs(et) <= LIMITE_ERROR_ANGULAR_RAPIDO
                and discrepancia <= LIMITE_DISCREPANCIA_RAPIDO
                and (math.isinf(f) or f > normal + DISTANCIA_ADICIONAL_RAPIDA)
                and v == V_CRUCERO
                and self.velocidad_recta == V_CRUCERO_RAPIDO
            )
            if self.scan_id != self.ultimo_scan_rapido:
                self.ultimo_scan_rapido = self.scan_id
                self.racha_rapido = self.racha_rapido + 1 if apto_rapido else 0
            if apto_rapido and self.racha_rapido >= N_BARRIDOS_VELOCIDAD_RAPIDA:
                v = self.velocidad_recta
                perfil = 'rapido'
            elif v == V_CRUCERO:
                perfil = 'normal'
            else:
                perfil = 'aproximacion'
            self.publicar(v,max(-MAX_OMEGA,min(MAX_OMEGA,w)))
            self.registrar(f'SEGUIR_RAMAL {self.direccion}; perfil={perfil}; modo={modo}; '
                           f'avance={avance:.3f}; frente={f:.3f}; '
                           f'ey={ey:+.4f}; et={math.degrees(et):+.2f}',avance)
            return
        if self.estado == 'PARADA_FINAL_CRUCE':
            self.publicar()
            if time.monotonic()-self.t_parada_final<REPOSO_FINAL:return
            if self.odom is None or self.last_odom is None or time.monotonic()-self.last_odom>MAX_EDAD:
                self.fallar('Odometria obsoleta al validar reposo');return
            tw=self.odom.twist.twist
            if abs(tw.linear.x)>0.005 or abs(tw.angular.z)>0.02:
                self.fallar('El robot no esta en reposo ante la pared final');return
            f=frontal(self.scan) if self.scan is not None else None
            if f is None or not math.isfinite(f):
                self.fallar('No hay lectura frontal final finita'); return
            self.terminar(f'Recorrido cruce + {self.direccion} completado; '
                         f'frente final={f:.3f} m; '
                         f'causa={self.causa_parada}; robot detenido')
            return
        super().control()


def main():
    p=argparse.ArgumentParser(description='Fase 4.6: comparar velocidades rectas en cruce +')
    grupo=p.add_mutually_exclusive_group()
    grupo.add_argument('--mover',action='store_true',help='Autorizar movimiento en Gazebo')
    grupo.add_argument('--diagnostico',action='store_true',help='Pasivo, por defecto')
    p.add_argument('--direccion',choices=('izquierda','derecha','frente'),required=True)
    p.add_argument('--velocidad-recta',type=float,choices=(0.04,0.06),default=0.04,
                   help='Velocidad objetivo para tramo recto: 0.04 control; 0.06 ensayo')
    a=p.parse_args()
    rclpy.init()
    n=NavegacionCompletaCruce(mover=a.mover,direccion=a.direccion)
    n.velocidad_recta = a.velocidad_recta
    n.get_logger().info(
        f'FASE 4.6: velocidad recta={a.velocidad_recta:.3f} m/s; '
        'solo seguimiento bilateral estable; aproximacion, entrada, giro y frenado sin cambios')
    try:
        while rclpy.ok() and not n.terminado:
            rclpy.spin_once(n,timeout_sec=0.1)
    except KeyboardInterrupt:
        n.get_logger().warning('Ensayo interrumpido: orden de velocidad cero')
    finally:
        n.cerrar(); n.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
