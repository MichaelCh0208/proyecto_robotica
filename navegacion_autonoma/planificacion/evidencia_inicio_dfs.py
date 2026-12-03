"""Validador puro de inicio de sesión DFS: no ROS, no movimiento, no mapa global.

Las referencias geométricas son indicios locales para habilitar la salida de S,
NO una prueba de que el laberinto completo sea transitable.
"""
from __future__ import annotations
import math
from collections import deque
from dataclasses import dataclass
from statistics import median

@dataclass(frozen=True)
class MuestraOdom:
    tiempo: float
    x: float
    y: float
    yaw: float
    velocidad_lineal: float
    velocidad_angular: float

    def __post_init__(self):
        if not all(math.isfinite(v) for v in vars(self).values()):
            raise ValueError('Odometría con valores no finitos')


class ValidadorInicio:
    def __init__(self, *, sesion_odom: str, muestras: int = 5,
                 duracion_reposo: float = .4, max_edad: float = .8,
                 ancho_min: float = .45, ancho_max: float = 1.15,
                 distancia_frontal_min: float = .65):
        if not isinstance(sesion_odom, str) or not sesion_odom.strip():
            raise ValueError('Identificador de sesión requerido')
        if not isinstance(muestras, int) or isinstance(muestras,bool) or muestras < 2:
            raise ValueError('Cantidad de muestras inválida')
        if not all(math.isfinite(v) and v > 0 for v in (duracion_reposo,max_edad,ancho_min,ancho_max,distancia_frontal_min)) or ancho_max <= ancho_min:
            raise ValueError('Parámetros geométricos o temporales inválidos')
        self.sesion_odom=sesion_odom
        self.muestras=muestras
        self.duracion_reposo=duracion_reposo
        self.max_edad=max_edad
        self.ancho_min=ancho_min
        self.ancho_max=ancho_max
        self.distancia_frontal_min=distancia_frontal_min
        self.odoms=deque(maxlen=muestras)
        self.inicio_reposo=None
        self.ultimo_scan=None
        self.scan_apto=False
        self.geometria=None
        self.racha_scan=0
        self.ultimo_tiempo_odom=None

    def registrar_odom(self, muestra: MuestraOdom):
        if not isinstance(muestra, MuestraOdom):
            raise TypeError('Se requiere MuestraOdom')
        if self.ultimo_tiempo_odom is not None and muestra.tiempo <= self.ultimo_tiempo_odom:
            raise ValueError('Tiempo odométrico no creciente')
        self.ultimo_tiempo_odom=muestra.tiempo
        quieto=(abs(muestra.velocidad_lineal)<=.015 and abs(muestra.velocidad_angular)<=.05)
        if not quieto:
            self.odoms.clear()
            self.inicio_reposo=None
        else:
            if self.inicio_reposo is None:
                self.inicio_reposo=muestra.tiempo
            self.odoms.append(muestra)

    @staticmethod
    def _sector(ranges, angle_min, angle_increment, center, halfwidth=.12):
        valores=[]
        for i,r in enumerate(ranges):
            ang=angle_min+i*angle_increment
            delta=math.atan2(math.sin(ang-center), math.cos(ang-center))
            if abs(delta)<=halfwidth and math.isfinite(r) and r>0:
                valores.append(r)
        return median(valores) if len(valores)>=3 else None

    def registrar_scan(self, *, tiempo: float, ranges, angle_min: float,
                       angle_increment: float, range_min: float, range_max: float):
        if not all(math.isfinite(v) for v in (tiempo, angle_min, angle_increment, range_min, range_max)) or angle_increment<=0 or range_min<0 or range_max<=range_min or len(ranges)<30:
            raise ValueError('Barrido inválido')
        if self.ultimo_scan is not None and tiempo <= self.ultimo_scan:
            raise ValueError('Tiempo LiDAR no creciente')
        self.ultimo_scan=tiempo
        self.scan_apto=False
        self.geometria=None
        # Sector izquierdo (+90°), derecho (-90°), frontal (0°).
        def extraer(center):
            valores=[]
            for i,r in enumerate(ranges):
                ang=angle_min+i*angle_increment
                delta=math.atan2(math.sin(ang-center),math.cos(ang-center))
                if abs(delta)<=.12:
                    try: val=float(r)
                    except (ValueError, TypeError): continue
                    if math.isfinite(val) and range_min<=val<=range_max:
                        valores.append(val)
            return median(valores) if len(valores)>=3 else None
        izquierda=extraer(math.pi/2)
        derecha=extraer(-math.pi/2)
        frente=extraer(0)
        # Inf en el sector frontal significa que no hay retorno dentro del alcance.
        # Nunca se equipara a espacio ilimitado; solo se requiere rango máximo suficiente.
        frontal_ok=(frente is not None and frente>=self.distancia_frontal_min)
        if frente is None and range_max>=self.distancia_frontal_min:
            frontal_indices=[i for i in range(len(ranges)) if abs(math.atan2(math.sin(angle_min+i*angle_increment),math.cos(angle_min+i*angle_increment)))<=.12]
            frontal_ok=(len(frontal_indices)>=3 and all(
                isinstance(ranges[i], (float,int)) and
                (math.isinf(ranges[i]) and ranges[i]>0 or
                 math.isfinite(ranges[i]) and ranges[i]>=self.distancia_frontal_min)
                for i in frontal_indices))
        if izquierda is None or derecha is None:
            self.racha_scan=0
            return
        ancho=izquierda+derecha
        centrado=abs(izquierda-derecha)/2<=.12
        if self.ancho_min<=ancho<=self.ancho_max and centrado and frontal_ok:
            self.racha_scan+=1
            self.scan_apto=self.racha_scan>=5
            self.geometria={'ancho_estimado_m':ancho,'distancia_izquierda_m':izquierda,
                            'distancia_derecha_m':derecha,'frente_sin_obstaculo_proximo':True}
        else:
            self.racha_scan=0

    def resultado(self, tiempo_actual: float):
        if not math.isfinite(tiempo_actual):
            raise ValueError('Tiempo inválido')
        validas=len(self.odoms)>=self.muestras
        actual=self.odoms[-1] if self.odoms else None
        duracion= (actual.tiempo-self.inicio_reposo if actual and self.inicio_reposo is not None else 0.)
        reciente=(actual is not None and 0<=tiempo_actual-actual.tiempo<=self.max_edad and
                  self.ultimo_scan is not None and 0<=tiempo_actual-self.ultimo_scan<=self.max_edad)
        listo=(validas and duracion>=self.duracion_reposo and reciente and self.scan_apto)
        return {'sesion_odom': self.sesion_odom,
                'estado': 'inicio_validado' if listo else 'pendiente',
                'odometria_reciente': bool(actual and 0<=tiempo_actual-actual.tiempo<=self.max_edad),
                'scan_reciente': bool(self.ultimo_scan is not None and 0<=tiempo_actual-self.ultimo_scan<=self.max_edad),
                'robot_detenido': bool(validas and duracion>=self.duracion_reposo),
                'entrada_habilitada':bool(self.scan_apto and reciente),
                'muestras_reposo':len(self.odoms), 'barridos_geometricos_consecutivos':self.racha_scan, 'duracion_reposo_s':round(duracion,3),
                'pose_odom':({'x':actual.x,'y':actual.y,'yaw':actual.yaw,
                              'velocidad_lineal':actual.velocidad_lineal,
                              'velocidad_angular':actual.velocidad_angular} if actual else None),
                'geometria_local':self.geometria,
                'advertencia':'Validación local de la entrada, no es comprobación global ni autorización de movimiento.'}
