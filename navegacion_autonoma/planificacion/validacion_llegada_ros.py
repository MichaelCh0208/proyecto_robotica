"""Validación PASIVA de un ensayo de aproximación basado en eventos ROS.

NO confirma intersecciones, no registra nodos DFS, no publica velocidades.
Requiere secuencia completa de eventos y nuevas mediciones odométricas en reposo.
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
from typing import Optional


@dataclass(frozen=True)
class PoseReposo:
    x: float
    y: float
    yaw: float
    v: float
    omega: float
    recibido_s: float

    def __post_init__(self):
        if not all(math.isfinite(q) for q in (self.x, self.y, self.yaw, self.v,
                                              self.omega, self.recibido_s)):
            raise ValueError('Odometría no finita')


def extraer_pose_odom(msg, recibido_s: float) -> PoseReposo:
    """Extrae posición, yaw y velocidades del mensaje nav_msgs/Odometry."""
    q = msg.pose.pose.orientation
    n2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
    if not math.isfinite(n2) or n2 < 0.5 or n2 > 1.5:
        raise ValueError('Cuaternión odométrico inválido')
    norm = math.sqrt(n2)
    xq, yq, zq, wq = q.x/norm, q.y/norm, q.z/norm, q.w/norm
    yaw = math.atan2(2*(wq*zq + xq*yq), 1 - 2*(yq*yq + zq*zq))
    pos, vel = msg.pose.pose.position, msg.twist.twist
    return PoseReposo(float(pos.x), float(pos.y), yaw, float(vel.linear.x),
                      float(vel.angular.z), float(recibido_s))


class ValidadorLlegada:
    """Máquina de estados independiente de ROS, sin efectos sobre DFS."""
    SECUENCIA = ('BUSCAR_CRUCE', 'APROXIMAR', 'PARADA_CENTRO')

    def __init__(self, id_maniobra: str, *, muestras_reposo: int = 5,
                 ventana_min_s: float = 0.4, v_max: float = 0.015,
                 omega_max: float = 0.05, max_edad_scan_s: float = 1.0,
                 max_edad_odom_s: float = 0.5):
        if not id_maniobra or not id_maniobra.strip():
            raise ValueError('ID requerido')
        if muestras_reposo < 2 or ventana_min_s <= 0:
            raise ValueError('Ventana de reposo inválida')
        self.id_maniobra = id_maniobra
        self.muestras_reposo = muestras_reposo
        self.ventana_min_s = ventana_min_s
        self.v_max, self.omega_max = v_max, omega_max
        self.max_edad_scan_s, self.max_edad_odom_s = max_edad_scan_s, max_edad_odom_s
        self.etapa = -1
        self.iniciada = False
        self.completada_s: Optional[float] = None
        self.fallida = False
        self.ultimo_scan_s: Optional[float] = None
        self.ultima_odom: Optional[PoseReposo] = None
        self.reposos: list[PoseReposo] = []
        # Comienzo de la ventana continua de reposo; independiente del número de muestras.
        self.inicio_reposo_s: Optional[float] = None
        self.motivo = 'Esperando inicio de maniobra'
        self._ultimo_evento_s = float('-inf')

    def registrar_scan(self, recibido_s: float):
        if not math.isfinite(recibido_s):
            raise ValueError('Tiempo inválido')
        self.ultimo_scan_s = recibido_s

    def registrar_odom(self, pose: PoseReposo):
        self.ultima_odom = pose
        if self.completada_s is None or self.fallida or pose.recibido_s < self.completada_s:
            return
        # Solo muestras NUEVAS después del evento terminal, sin duplicados.
        if self.reposos and pose.recibido_s <= self.reposos[-1].recibido_s:
            return
        if abs(pose.v) > self.v_max or abs(pose.omega) > self.omega_max:
            self.reposos.clear()
            self.inicio_reposo_s = None
            self.motivo = 'Se detectó movimiento; reiniciar ventana de reposo'
            return
        if self.inicio_reposo_s is None:
            self.inicio_reposo_s = pose.recibido_s
        self.reposos.append(pose)
        # Se limita la memoria sin perder el tiempo desde el primer reposo continuo.
        self.reposos = self.reposos[-self.muestras_reposo:]

    def registrar_evento(self, texto: str, recibido_s: float) -> bool:
        """Devuelve True si el evento pertenece a la maniobra objetivo."""
        evento = json.loads(texto)
        if not isinstance(evento, dict) or evento.get('id_maniobra') != self.id_maniobra:
            return False
        t = evento.get('instante_monotonico')
        if not isinstance(t, (int,float)) or isinstance(t,bool) or not math.isfinite(t):
            raise ValueError('Evento sin tiempo monótono válido')
        if t < self._ultimo_evento_s:
            raise ValueError('Eventos fuera de orden')
        self._ultimo_evento_s = t
        tipo = evento.get('evento')
        estado = evento.get('estado_controlador')
        if tipo == 'fallida':
            self.fallida = True
            self.motivo = 'El controlador informó fallo: ' + str(evento.get('detalle', ''))
            return True
        if self.fallida or self.completada_s is not None:
            return True
        if tipo == 'iniciada':
            if self.iniciada:
                raise ValueError('Inicio duplicado')
            self.iniciada = True
            self.motivo = 'Inicio recibido; esperando estados'
        elif tipo == 'estado':
            if not self.iniciada:
                raise ValueError('Estado recibido sin inicio')
            siguiente = self.etapa + 1
            if siguiente < len(self.SECUENCIA) and estado == self.SECUENCIA[siguiente]:
                self.etapa = siguiente
            elif self.etapa >= 0 and estado == self.SECUENCIA[self.etapa]:
                pass
            else:
                raise ValueError(f'Transición inesperada: {estado}')
            self.motivo = f'Estado recibido: {estado}'
        elif tipo == 'completada':
            if not self.iniciada or self.etapa != len(self.SECUENCIA)-1 or estado != 'PARADA_CENTRO':
                raise ValueError('Completada sin secuencia de aproximación válida')
            if not math.isfinite(recibido_s) or abs(recibido_s - t) > 2.0:
                raise ValueError('Evento completada desactualizado o reloj incompatible')
            self.completada_s = recibido_s
            self.reposos.clear()
            self.inicio_reposo_s = None
            self.motivo = 'Completada recibida; comprobando reposo odométrico'
        else:
            raise ValueError('Tipo de evento no reconocido')
        return True

    def resultado(self, ahora_s: float) -> dict:
        if self.fallida:
            estado = 'fallida'
        elif self.completada_s is None:
            estado = 'esperando_eventos'
        elif (self.ultima_odom is None or self.ultimo_scan_s is None
              or ahora_s-self.ultima_odom.recibido_s > self.max_edad_odom_s
              or ahora_s-self.ultimo_scan_s > self.max_edad_scan_s):
            estado = 'sensores_desactualizados'
        elif (len(self.reposos) < self.muestras_reposo or
              self.inicio_reposo_s is None or
              self.reposos[-1].recibido_s-self.inicio_reposo_s < self.ventana_min_s):
            estado = 'verificando_reposo'
        else:
            estado = 'reposo_validado'
        pose = self.ultima_odom
        return {
            'id_maniobra': self.id_maniobra,
            'estado': estado,
            'evento_controlador_completado': self.completada_s is not None,
            'muestras_reposo': len(self.reposos),
            'centro_geometrico_validado': False,
            'nodo_dfs_registrado': False,
            'motivo': self.motivo,
            'pose_odom': None if pose is None else {
                'x': pose.x, 'y': pose.y, 'yaw': pose.yaw,
                'velocidad_lineal': pose.v, 'velocidad_angular': pose.omega},
        }
