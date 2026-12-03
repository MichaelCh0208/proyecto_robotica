"""Extensión conservadora del orquestador DFS para entrada S y salida G.

LÓGICA PURA: no detecta salida, no ejecuta ROS, no detiene motores.
Las confirmaciones externas son responsabilidad del adaptador de sensores.
La coordenada de S solo vale en la sesión odométrica activa.
"""
from __future__ import annotations
from dataclasses import dataclass
import math
from typing import Optional

try:
    from .orquestador_dfs import OrquestadorDFS, ResultadoOrquestacion
    from .reconocimiento_espacial import Centro
except ImportError:
    from orquestador_dfs import OrquestadorDFS, ResultadoOrquestacion
    from reconocimiento_espacial import Centro


@dataclass(frozen=True)
class EvidenciaObjetivo:
    """Declaración externa comprobable; no es un detector de salidas.

    El adaptador debe comprobar que `fuente` realmente verificó la salida
    (marcador sensorial o región de evaluación aislada del planificador).
    """
    id_maniobra: str
    sesion_odom: str
    posicion: Centro
    instante_s: float
    fuente: str
    salida_confirmada: bool


class OrquestadorLaberintoDFS(OrquestadorDFS):
    def __init__(self, *, sesion_odom: str, radio_m: float = 0.10,
                 id_inicio: str = 'S', id_objetivo: str = 'G'):
        super().__init__(radio_m=radio_m)
        if not isinstance(sesion_odom, str) or not sesion_odom.strip():
            raise ValueError('Se necesita identificador de sesión odométrica')
        if (not isinstance(id_inicio, str) or not id_inicio.strip() or
                not isinstance(id_objetivo, str) or not id_objetivo.strip() or
                id_inicio == id_objetivo):
            raise ValueError('Identificadores de inicio y objetivo inválidos')
        self.sesion_odom = sesion_odom
        self.id_inicio = id_inicio
        self.id_objetivo = id_objetivo
        self.inicio: Optional[Centro] = None
        self._terminacion: Optional[str] = None

    def registrar_inicio(self, posicion: Centro, *, tiempo_s: float,
                         odometria_reciente: bool, robot_detenido: bool,
                         entrada_habilitada: bool, salida_inicial: str = 'frente') -> None:
        """Registra S sin inventar geometría de intersección.

        entrada_habilitada es una confirmación EXTERNA, no una inferencia DFS.
        """
        t = self._reloj(tiempo_s)
        if self._raiz_registrada or self.inicio is not None:
            raise RuntimeError('Ya se registró la entrada')
        if not isinstance(posicion, Centro):
            raise TypeError('La entrada requiere una pose odométrica válida')
        if not (odometria_reciente is True and robot_detenido is True and
                entrada_habilitada is True):
            raise RuntimeError('Entrada no validada: falta odometría, reposo o pasillo')
        self.dfs.registrar_raiz(self.id_inicio, (salida_inicial,))
        self.registro.registrar('nodo_nuevo_registrado', t, nodo=self.id_inicio,
                               x=posicion.x, y=posicion.y, detalle='entrada de la sesión')
        self.inicio = posicion
        self._raiz_registrada = True
        self._actualizar_reloj(t)

    def registrar_raiz(self, *args, **kwargs):
        raise RuntimeError('En el modo laberinto registre la entrada S con registrar_inicio')

    def proponer(self, *, tiempo_s: float, limite_s: float) -> ResultadoOrquestacion:
        if self._terminacion:
            return ResultadoOrquestacion(self._terminacion, 'ninguna',
                                         'La sesión ya terminó: no se permiten maniobras')
        r = super().proponer(tiempo_s=tiempo_s, limite_s=limite_s)
        if r.estado == 'completado':
            self._terminacion = 'sin_salida'
            return ResultadoOrquestacion('sin_salida', 'ninguna',
                                         'DFS agotó sus ramales sin confirmar G')
        return r

    def confirmar_llegada(self, *args, **kwargs):
        if self._terminacion:
            raise RuntimeError('Sesión terminada')
        return super().confirmar_llegada(*args, **kwargs)

    def _preparar_confirmacion(self, id_maniobra: str, tiempo_s: float,
                               controlador_confirma_llegada: bool,
                               robot_detenido_confirmado: bool):
        t = self._reloj(tiempo_s)
        if self._terminacion:
            raise RuntimeError('La sesión ya terminó')
        p = self.dfs.pendiente
        if p is None or p.id_maniobra != id_maniobra:
            raise ValueError('ID diferente de la maniobra pendiente')
        if self.supervisor.estado != 'en_curso':
            raise RuntimeError('La maniobra no está supervisada')
        if controlador_confirma_llegada is not True or robot_detenido_confirmado is not True:
            raise RuntimeError('Se exige llegada física y reposo verificados')
        r = self.supervisor.verificar_tiempo(id_maniobra, t)
        if r.estado == 'bloqueado':
            return (t, p, self._sincronizar_bloqueo(id_maniobra, t, r.razon))
        return t, p, None

    def _registrar_transicion(self, p, id_nodo: str, posicion: Centro, t: float,
                              *, nuevo: bool = False, detalle: str = ''):
        if nuevo:
            self.registro.registrar('nodo_nuevo_registrado', t, nodo=id_nodo,
                                   x=posicion.x, y=posicion.y, detalle=detalle)
        else:
            self.registro.registrar('nodo_reconocido', t, nodo=id_nodo,
                                   x=posicion.x, y=posicion.y, detalle=detalle)
        self.registro.registrar('llegada_confirmada_controlador', t,
                               id_maniobra=p.id_maniobra, destino=id_nodo)
        self.registro.registrar('llegada_registrada_dfs', t, origen=p.origen,
                               destino=id_nodo, id_maniobra=p.id_maniobra,
                               decision=p.tipo, salida=p.salida)
        self.supervisor.consumir_llegada(p.id_maniobra)
        self._actualizar_reloj(t)

    def confirmar_regreso_inicio(self, id_maniobra: str, posicion: Centro, *,
                                 tiempo_s: float, controlador_confirma_llegada: bool,
                                 robot_detenido_confirmado: bool):
        """Permite retroceder hacia S, que no tiene ObservacionCruce."""
        t, p, bloqueado = self._preparar_confirmacion(
            id_maniobra, tiempo_s, controlador_confirma_llegada, robot_detenido_confirmado)
        if bloqueado is not None:
            return bloqueado
        if p.tipo not in ('retroceder','retornar_ciclo') or p.destino_esperado != self.id_inicio:
            raise RuntimeError('No hay retorno DFS pendiente a S')
        if not isinstance(posicion, Centro) or posicion.distancia(self.inicio) > self.reconocedor.radio_m:
            return self.fallar(id_maniobra, 'identidad_indeterminada', tiempo_s=t)
        self.supervisor.notificar(id_maniobra, 'llegada_confirmada', ahora_s=t)
        self.dfs.confirmar_llegada(id_maniobra, self.id_inicio,
                                   self.dfs.nodos[self.id_inicio].salidas,
                                   self.dfs.nodos[self.id_inicio].salidas[0],
                                   confirmada=True)
        self._registrar_transicion(p, self.id_inicio, posicion, t, detalle='regreso al inicio')
        return ResultadoOrquestacion('llegada_registrada', 'ninguna', 'Regreso a S confirmado', id_maniobra)

    def confirmar_salida(self, evidencia: EvidenciaObjetivo, *, tiempo_s: float,
                         controlador_confirma_llegada: bool,
                         robot_detenido_confirmado: bool,
                         salida_regreso: str = 'atras') -> ResultadoOrquestacion:
        """Cierra por G únicamente ante una maniobra pendiente y evidencia externa.

        No autoriza la parada física: un supervisor ROS debe mantener v=w=0.
        """
        if not isinstance(evidencia, EvidenciaObjetivo):
            raise TypeError('Se requiere una evidencia de objetivo explícita')
        t, p, bloqueado = self._preparar_confirmacion(
            evidencia.id_maniobra, tiempo_s, controlador_confirma_llegada,
            robot_detenido_confirmado)
        if bloqueado is not None:
            return bloqueado
        if p.tipo != 'explorar':
            raise RuntimeError('G solo puede confirmarse durante exploración')
        if (evidencia.sesion_odom != self.sesion_odom or
            evidencia.salida_confirmada is not True or
            not isinstance(evidencia.fuente, str) or not evidencia.fuente.strip() or
            not isinstance(evidencia.posicion, Centro) or
            not isinstance(evidencia.instante_s, (int,float)) or
            isinstance(evidencia.instante_s, bool) or not math.isfinite(evidencia.instante_s) or
            evidencia.instante_s < self._ultima_hora or evidencia.instante_s > t):
            raise RuntimeError('Evidencia de salida ausente, incompatible o fuera de tiempo')
        if self.id_objetivo in self.dfs.nodos:
            raise RuntimeError('G ya está registrado')
        if not isinstance(salida_regreso, str) or not salida_regreso.strip():
            raise ValueError('La salida de regreso debe ser válida')
        # Los datos de G proceden del verificador externo. No es un cruce detectado.
        self.supervisor.notificar(p.id_maniobra, 'llegada_confirmada', ahora_s=t)
        self.dfs.confirmar_llegada(p.id_maniobra, self.id_objetivo,
                                   (salida_regreso,), salida_regreso, confirmada=True)
        self._registrar_transicion(p, self.id_objetivo, evidencia.posicion, t,
                                  nuevo=True, detalle='salida verificada: '+evidencia.fuente)
        self.registro.registrar('exploracion_finalizada', t, nodo=self.id_objetivo,
                               detalle='Objetivo G confirmado; detener exploración')
        self._terminacion = 'salida_encontrada'
        return ResultadoOrquestacion('salida_encontrada', 'solicitar_parada',
                                     'G registrado; la parada debe mantenerse externamente',
                                     p.id_maniobra)
