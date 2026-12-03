"""Máquina de estados ROS-free del seguimiento de pasillo N0.

Recibe mensajes de sensores ya recibidos y conserva el algoritmo y umbrales
del ensayo original. No crea nodos, publicadores, suscripciones ni timers.
"""
from __future__ import annotations

from collections import deque
from statistics import median
import math
from pathlib import Path
import sys
import time
from typing import Callable, Optional


V_AVANCE = 0.030
V_PRECAUCION = 0.015
W_MAX = 0.12
MAX_AVANCE = 2.20
MAX_TIEMPO = 120.0
UMBRAL_PARADA = 0.55
UMBRAL_PERMANENCIA = 0.58
UMBRAL_PRECAUCION = 0.90
UMBRAL_LATERAL = 0.20
MAX_EDAD = 0.70
MAX_DERIVA_LATERAL = 0.12
MAX_DESVIACION_RUMBO = math.radians(12)
MUESTRAS = 5
TIEMPO_RECUPERACION = 3.0
UMBRAL_REPOSO_V = 0.005
UMBRAL_REPOSO_W = 0.02


def limitar(valor, inferior, superior):
    return min(superior, max(inferior, valor))


def normalizar(rad):
    return (rad + math.pi) % (2 * math.pi) - math.pi


def desplazamiento_local(inicio, actual, rumbo):
    dx, dy = actual[0] - inicio[0], actual[1] - inicio[1]
    return (dx * math.cos(rumbo) + dy * math.sin(rumbo),
            -dx * math.sin(rumbo) + dy * math.cos(rumbo))


def evaluar_medicion(lectura, pose, inicio, *, max_avance=MAX_AVANCE):
    """Comprueba datos físicos; no confunde fallo de sensor con pared."""
    if lectura is None or len(lectura) != 5 or any(not math.isfinite(float(x)) for x in lectura):
        raise ValueError('LiDAR incompleto o no finito')
    ey, et, frontal, izquierda, derecha = map(float, lectura)
    if not all(math.isfinite(float(x)) for x in (*pose, *inicio)):
        raise ValueError('Odometria invalida')
    if frontal <= 0 or min(izquierda, derecha) <= UMBRAL_LATERAL:
        raise ValueError('Separacion frontal/lateral insegura')
    avance, deriva = desplazamiento_local(inicio[:2], pose[:2], inicio[2])
    if avance < -0.03 or avance > max_avance:
        raise ValueError('Limite de avance alcanzado')
    if abs(deriva) > MAX_DERIVA_LATERAL or abs(normalizar(pose[2] - inicio[2])) > MAX_DESVIACION_RUMBO:
        raise ValueError('Deriva odometrica excesiva')
    if abs(ey) > 0.12 or abs(et) > math.radians(15):
        raise ValueError('Error lateral/angular LiDAR excesivo')
    if abs((izquierda + derecha) - 0.80) > 0.20:
        raise ValueError('Paredes no compatibles con pasillo de 0.80 m')
    return {'avance_m': avance, 'deriva_m': deriva, 'ey_m': ey, 'et_rad': et,
            'frontal_m': frontal}


def comando_control(ey, et, frontal, izquierda, derecha, corrigiendo):
    """Ley Fase 1 original: theta_obj=clip(2 ey, ±10°), w=theta_obj-et."""
    inicio_lateral, fin_lateral = 0.015, 0.005
    inicio_angular, fin_angular = math.radians(2), math.radians(.5)
    if not corrigiendo and (abs(ey) > inicio_lateral or abs(et) > inicio_angular):
        corrigiendo = True
    elif corrigiendo and abs(ey) < fin_lateral and abs(et) < fin_angular:
        corrigiendo = False
    theta_obj = limitar(2.0 * ey, -math.radians(10), math.radians(10))
    w = limitar(theta_obj - et, -W_MAX, W_MAX) if corrigiendo else 0.0
    v = V_PRECAUCION if min(izquierda, derecha) < .27 or frontal < UMBRAL_PRECAUCION else V_AVANCE
    return v, w, corrigiendo


def actualizar_racha_recuperacion(racha, geometria_valida, robot_detenido):
    """Solo cuenta barridos válidos consecutivos con odometría en reposo."""
    return racha + 1 if geometria_valida and robot_detenido else 0


def cargar_estimador():
    ruta = Path(__file__).resolve().parent
    if str(ruta) not in sys.path:
        sys.path.insert(0, str(ruta))
    from estimador_paredes_n0_dfs import estimar_errores_paredes_detalle
    return estimar_errores_paredes_detalle


class SeguimientoPasilloCore:
    """Seguimiento desacoplado; `paso` retorna cambios por inspección de estado."""
    def __init__(self, *, mover=False, validar_cierre_reposo=False,
                 max_segundos=MAX_TIEMPO, max_avance=MAX_AVANCE,
                 estimador: Optional[Callable] = None,
                 publicador_externo: Optional[Callable[[], bool]] = None,
                 log: Optional[Callable[[str, str], None]] = None,
                 reloj: Callable[[], float] = time.monotonic):
        self.mover = bool(mover)
        self.validar_cierre_reposo = bool(validar_cierre_reposo)
        self.max_segundos, self.max_avance = max_segundos, max_avance
        self.estimar_errores = estimador or cargar_estimador()
        self._hay_publicador_externo = publicador_externo or (lambda: False)
        self._log = log or (lambda nivel, mensaje: None)
        self._reloj = reloj
        self.scan = self.odom = None
        self.tscan = self.todom = None
        self.seq_scan = self.seq_odom = 0
        self.procesado = -1
        self.lecturas = deque(maxlen=MUESTRAS)
        self.p0 = None
        self.corrigiendo = False
        self.estado = 'ESPERA_SENSORES'
        self.validacion_cierre_iniciada = False
        self.motivo = ''
        self.racha_cierre = self.reposo = 0
        self.ultima_odom_reposo = -1
        self.start = self._reloj()
        self.last_cmd = (0.0, 0.0)
        self.command_sequence = 0
        self.info = None
        self.finalizado = False
        self.last_log = 0.0
        self.inicio_recuperacion = None
        self.racha_recuperacion = 0
        self.rechazos = {}
        self.ultimo_rechazo = None
        self.recuperaciones = 0
        self.eventos_recuperacion = []

    def recibir_scan(self, msg, recibido_s):
        self.scan, self.tscan = msg, recibido_s
        self.seq_scan += 1

    def recibir_odom(self, msg, recibido_s):
        self.odom, self.todom = msg, recibido_s
        self.seq_odom += 1

    def pose(self):
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        return p.x, p.y, yaw

    def comando(self, v=0., w=0.):
        self.last_cmd = (float(v), float(w)) if self.mover else (0.0, 0.0)
        self.command_sequence += 1

    def publicar_externo(self):
        return self._hay_publicador_externo()

    def detener(self, estado, motivo):
        self.comando()
        if estado == 'PARADA_CIERRE':
            self.reposo = 0
            self.racha_cierre = 0
            self.ultima_odom_reposo = self.seq_odom
        self.estado, self.motivo = estado, motivo
        self._log('info', f'PARADA: {estado}: {motivo}')

    def registrar_rechazo(self, motivo):
        self.ultimo_rechazo = motivo
        self.rechazos[motivo] = self.rechazos.get(motivo, 0) + 1

    def entrar_recuperacion(self, motivo, now):
        self.comando()
        self.estado = 'RECUPERAR_GEOMETRIA'
        self.motivo = 'Barrido no verificable: ' + motivo
        self.inicio_recuperacion = now
        self.racha_recuperacion = 0
        self.lecturas.clear()
        self.corrigiendo = False
        self.eventos_recuperacion.append({'evento': 'inicio', 'motivo': motivo,
                                          'tiempo_desde_inicio_s': round(now-self.start, 3)})
        self._log('warning', f'RECUPERAR_GEOMETRIA: {motivo}; movimiento detenido')

    def odometria_segura(self, pose):
        if not all(math.isfinite(float(z)) for z in pose):
            raise ValueError('Odometria invalida')
        if self.p0 is None:
            return
        avance, deriva = desplazamiento_local(self.p0[:2], pose[:2], self.p0[2])
        if avance < -0.03 or avance > self.max_avance + .01:
            raise ValueError('Desplazamiento fuera de limites')
        if abs(deriva) > MAX_DERIVA_LATERAL or abs(normalizar(pose[2]-self.p0[2])) > MAX_DESVIACION_RUMBO:
            raise ValueError('Deriva odometrica excesiva')

    def seguridad_bruta(self, scan):
        try:
            from .estimador_paredes_n0_dfs import _rayo
        except ImportError:
            from estimador_paredes_n0_dfs import _rayo
        frontal = [_rayo(scan, a) for a in list(range(0, 91, 5))+list(range(270, 360, 5))]
        validos = [v[0] for v in frontal if v is not None]
        if len(validos) < 8:
            return False, 'barrido_frontal_insuficiente'
        if min(validos) <= UMBRAL_LATERAL:
            return False, 'obstaculo_proximo'
        return True, None

    def procesar_recuperacion(self, now):
        self.comando()
        if now - self.inicio_recuperacion > TIEMPO_RECUPERACION:
            self.detener('fallo_seguridad', 'Geometria no recuperada en plazo')
            self.finalizado = True
            return
        if self.seq_scan == self.procesado:
            return
        self.procesado = self.seq_scan
        seguro, motivo_bruto = self.seguridad_bruta(self.scan)
        if not seguro:
            self.registrar_rechazo(motivo_bruto)
            self.racha_recuperacion = 0
            if motivo_bruto == 'obstaculo_proximo':
                self.detener('fallo_seguridad', 'Obstaculo demasiado proximo durante recuperacion')
                self.finalizado = True
            return
        lectura, motivo = self.estimar_errores(self.scan)
        if lectura is None:
            self.registrar_rechazo(motivo)
            self.racha_recuperacion = 0
            self.lecturas.clear()
            return
        tw = self.odom.twist.twist
        if abs(tw.linear.x) > UMBRAL_REPOSO_V or abs(tw.angular.z) > UMBRAL_REPOSO_W:
            self.racha_recuperacion = 0
            self.lecturas.clear()
            return
        try:
            pose = self.pose()
            self.odometria_segura(pose)
            if self.p0 is not None:
                evaluar_medicion(lectura, pose, self.p0, max_avance=self.max_avance)
        except (ValueError, TypeError, OverflowError) as err:
            self.detener('fallo_seguridad', str(err))
            self.finalizado = True
            return
        self.lecturas.append(lectura)
        self.racha_recuperacion = actualizar_racha_recuperacion(
            self.racha_recuperacion, True, True)
        if self.racha_recuperacion >= MUESTRAS:
            self.estado = 'SEGUIR_PASILLO'
            self.motivo = 'Geometria recuperada con robot detenido'
            self.inicio_recuperacion = None
            self.recuperaciones += 1
            self.eventos_recuperacion.append({'evento': 'recuperada',
                                              'tiempo_desde_inicio_s': round(now-self.start, 3)})
            self._log('info', 'Geometria recuperada; evaluando movimiento en siguiente barrido')

    def paso(self, now=None):
        if self.finalizado:
            return
        now = self._reloj() if now is None else now
        if now - self.start > self.max_segundos:
            self.detener('limite_tiempo', 'Se excedio el tiempo de ensayo')
            self.finalizado = True
            return
        if self.odom is None or self.scan is None:
            self.comando()
            return
        if now - self.todom > MAX_EDAD or now - self.tscan > MAX_EDAD:
            self.detener('fallo_seguridad', 'LiDAR u odometria obsoletos')
            self.finalizado = True
            return
        if self.publicar_externo():
            self.detener('fallo_seguridad', 'Otro publicador /cmd_vel')
            self.finalizado = True
            return
        try:
            self.odometria_segura(self.pose())
        except (ValueError, TypeError, OverflowError) as err:
            self.detener('fallo_seguridad', str(err))
            self.finalizado = True
            return
        if self.validar_cierre_reposo and not self.validacion_cierre_iniciada:
            tw = self.odom.twist.twist
            valores = (tw.linear.x, tw.angular.z)
            if not all(math.isfinite(float(z)) for z in valores):
                self.detener('fallo_seguridad', 'Velocidad odometrica no finita')
                self.finalizado = True
                return
            if abs(tw.linear.x) > UMBRAL_REPOSO_V or abs(tw.angular.z) > UMBRAL_REPOSO_W:
                self.detener('fallo_seguridad', 'Robot no detenido antes de validar cierre')
                self.finalizado = True
                return
            seguro, motivo_bruto = self.seguridad_bruta(self.scan)
            if not seguro:
                self.detener('fallo_seguridad', 'Proximidad bruta: ' + str(motivo_bruto))
                self.finalizado = True
                return
            self.p0 = self.pose()
            self.procesado = self.seq_scan
            self.validacion_cierre_iniciada = True
            self.detener('PARADA_CIERRE', 'Validacion experimental sin publicador; no autoriza movimiento')
            return
        if self.estado == 'RECUPERAR_GEOMETRIA':
            self.procesar_recuperacion(now)
            return
        if self.estado == 'PARADA_CIERRE':
            self.comando()
            if self.validar_cierre_reposo:
                tw = self.odom.twist.twist
                if not all(math.isfinite(float(z)) for z in (tw.linear.x, tw.angular.z)):
                    self.detener('fallo_seguridad', 'Velocidad odometrica no finita')
                    self.finalizado = True
                    return
                seguro, motivo_bruto = self.seguridad_bruta(self.scan)
                if not seguro:
                    self.detener('fallo_seguridad', 'Proximidad bruta: ' + str(motivo_bruto))
                    self.finalizado = True
                    return
                if abs(tw.linear.x) > UMBRAL_REPOSO_V or abs(tw.angular.z) > UMBRAL_REPOSO_W:
                    self.racha_cierre = 0
                    self.reposo = 0
            if self.seq_scan != self.procesado:
                self.procesado = self.seq_scan
                lectura, _ = self.estimar_errores(self.scan)
                try:
                    if lectura is None or lectura[2] > UMBRAL_PERMANENCIA:
                        raise ValueError('Frente no persistente')
                    evaluar_medicion(lectura, self.pose(), self.p0)
                    self.racha_cierre += 1
                except (ValueError, TypeError, OverflowError):
                    self.racha_cierre = 0
            if self.seq_odom != self.ultima_odom_reposo:
                self.ultima_odom_reposo = self.seq_odom
                tw = self.odom.twist.twist
                self.reposo = self.reposo + 1 if abs(tw.linear.x) <= .005 and abs(tw.angular.z) <= .02 else 0
            if self.racha_cierre >= MUESTRAS and self.reposo >= MUESTRAS:
                self.finalizado = True
                self.estado = 'cierre_frontal_candidato'
                self.motivo = 'Frente persistente, dos paredes y reposo; NO clasifica callejon sin salida'
            return
        if self.seq_scan == self.procesado:
            return
        self.procesado = self.seq_scan
        seguro, motivo_bruto = self.seguridad_bruta(self.scan)
        if not seguro:
            self.detener('fallo_seguridad', 'Chequeo proximidad: ' + motivo_bruto)
            self.finalizado = True
            return
        lectura, motivo = self.estimar_errores(self.scan)
        if lectura is None:
            self.registrar_rechazo(motivo)
            if not self.mover:
                self.detener('diagnostico_pasivo_incompleto', 'Geometria: ' + motivo)
                self.finalizado = True
            else:
                self.entrar_recuperacion(motivo, now)
            return
        self.lecturas.append(lectura)
        if len(self.lecturas) < MUESTRAS:
            self.comando()
            return
        pose = self.pose()
        if self.p0 is None:
            tw = self.odom.twist.twist
            if abs(tw.linear.x) > .005 or abs(tw.angular.z) > .02:
                self.detener('fallo_seguridad', 'El robot no estaba en reposo al iniciar')
                self.finalizado = True
                return
            self.p0 = pose
        avance_actual, _ = desplazamiento_local(self.p0[:2], pose[:2], self.p0[2])
        if avance_actual >= self.max_avance - .003:
            self.detener('limite_avance', 'Avance acotado completado')
            self.finalizado = True
            return
        try:
            self.info = evaluar_medicion(lectura, pose, self.p0, max_avance=self.max_avance)
        except (ValueError, TypeError, OverflowError) as err:
            self.detener('fallo_seguridad', str(err))
            self.finalizado = True
            return
        if self.info['frontal_m'] <= UMBRAL_PARADA:
            self.detener('PARADA_CIERRE', 'Proximidad a pared frontal; comprobando persistencia y reposo')
            return
        if not self.mover:
            self.comando()
            self.estado = 'diagnostico_pasivo_correcto'
            self.motivo = 'Dos segmentos laterales compatibles; no se emitieron comandos'
            self.finalizado = True
            return
        ey = median(z[0] for z in self.lecturas)
        et = median(z[1] for z in self.lecturas)
        v, w, self.corrigiendo = comando_control(
            ey, et, self.info['frontal_m'], lectura[3], lectura[4], self.corrigiendo)
        self.estado = 'SEGUIR_PASILLO'
        self.comando(v, w)
        if now - self.last_log > 2.0:
            self.last_log = now
            self._log('info', f"frente={self.info['frontal_m']:.3f} m; avance={self.info['avance_m']:.3f} m; ey={ey:+.3f}; et={math.degrees(et):+.2f} deg; v={v:.3f}; w={w:+.3f}")
