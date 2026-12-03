"""Opcion H: supervisor puro de maniobras para integracion DFS.

NO depende de ROS, NO mueve motores, NO llama a PlanificadorDFS.llegada,
NO recupera el estado interno del planificador y NO reintenta maniobras.

Contrato de integracion:
1) El orquestador obtiene una decision DFS (que ya queda pendiente).
2) registra una operacion mediante iniciar(...).
3) recibe telemetria/eventos EXTERNOS de un controlador que supervisa el robot.
4) solo cuando la llegada real al destino es confirmada, permite al
   orquestador invocar PlanificadorDFS.llegada(...).
5) ante fallo bloquea la progresion; se requiere resolver explícitamente el
   movimiento DFS pendiente antes de autorizar una nueva decision.

Las peticiones 'detener' son recomendaciones para el ORQUESTADOR, no
comandos efectivos a /cmd_vel. El programa ROS debe ejecutar una parada real.
"""
from dataclasses import dataclass
from math import isfinite
from typing import Optional


CAUSAS_FALLO = frozenset({
    'cruce_ambiguo', 'geometria_incompatible', 'identidad_indeterminada',
    'referencias_perdidas', 'giro_fallido', 'aproximacion_interrumpida',
    'tiempo_agotado', 'obstaculo_cercano', 'datos_invalidos',
    'parada_emergencia', 'fallo_controlador',
})


@dataclass(frozen=True)
class Dictamen:
    """Snapshot de estado; los dos últimos campos exponen el plazo reservado."""
    estado: str  # libre | en_curso | llegada_confirmada | bloqueado
    accion: str  # ninguna | esperar | autorizar_llegada | solicitar_parada
    razon: str
    id_maniobra: Optional[str]
    inicio_monotonico_s: Optional[float] = None
    limite_s: Optional[float] = None


class GestorFallos:
    """Compuerta conservadora para integrar estados del controlador con DFS.

    El tiempo se recibe como segundos monotónicos provistos desde fuera.
    Un aviso de 'giro_completado' NO es una llegada al siguiente nodo.
    """

    def __init__(self):
        self._estado = 'libre'
        self._id: Optional[str] = None
        self._inicio: Optional[float] = None
        self._limite: Optional[float] = None
        self._causa: Optional[str] = None
        self._ultimo_id: Optional[str] = None
        self._habilitada_llegada = False

    @property
    def estado(self) -> str:
        return self._estado

    def estado_actual(self) -> Dictamen:
        inicio = self._inicio
        limite = self._limite
        if self._estado == 'bloqueado':
            return Dictamen('bloqueado', 'solicitar_parada', self._causa or 'fallo',
                            self._id, inicio, limite)
        if self._estado == 'llegada_confirmada':
            return Dictamen('llegada_confirmada', 'autorizar_llegada',
                            'Esperando que el orquestador registre la llegada DFS',
                            self._id, inicio, limite)
        if self._estado == 'en_curso':
            return Dictamen('en_curso', 'esperar', 'Movimiento aun no confirmado',
                            self._id, inicio, limite)
        return Dictamen('libre', 'ninguna', 'Sin maniobra pendiente en el supervisor', None)

    def iniciar(self, id_maniobra: str, ahora_s: float, limite_s: float) -> Dictamen:
        if self._estado != 'libre':
            raise RuntimeError('No se puede iniciar otra maniobra con una anterior pendiente')
        if not isinstance(id_maniobra, str) or not id_maniobra.strip():
            raise ValueError('id_maniobra debe ser texto no vacio')
        if id_maniobra == self._ultimo_id:
            raise ValueError('No reutilizar el identificador de la maniobra anterior')
        if (not isinstance(ahora_s, (int, float)) or isinstance(ahora_s, bool)
                or not isfinite(ahora_s)):
            raise ValueError('ahora_s debe ser un numero finito')
        if (not isinstance(limite_s, (int, float)) or isinstance(limite_s, bool)
                or not isfinite(limite_s) or limite_s <= 0):
            raise ValueError('limite_s debe ser positivo y finito')
        self._estado = 'en_curso'
        self._id = id_maniobra
        self._inicio = float(ahora_s)
        self._limite = float(limite_s)
        self._causa = None
        self._habilitada_llegada = False
        return self.estado_actual()

    def verificar_tiempo(self, id_maniobra: str, ahora_s: float) -> Dictamen:
        self._validar_id(id_maniobra)
        if not isinstance(ahora_s, (int, float)) or isinstance(ahora_s, bool) or not isfinite(ahora_s):
            raise ValueError('ahora_s debe ser finito')
        if self._estado == 'en_curso':
            if ahora_s < self._inicio:
                raise ValueError('El reloj monotónico no puede retroceder')
            if ahora_s - self._inicio >= self._limite:
                self._bloquear('tiempo_agotado')
        return self.estado_actual()

    def notificar(self, id_maniobra: str, evento: str, *,
                  ahora_s: Optional[float] = None) -> Dictamen:
        """Eventos: giro_completado, tramo_completado, llegada_confirmada o causa de fallo.

        Los eventos parciales no autorizan PlanificadorDFS.llegada.
        Un evento de llegada ya validada por el controlador sí la habilita.
        Si se proporciona reloj, se comprueba el plazo ANTES de aceptar evento.
        """
        self._validar_id(id_maniobra)
        if ahora_s is not None:
            dictamen = self.verificar_tiempo(id_maniobra, ahora_s)
            if dictamen.estado == 'bloqueado':
                return dictamen
        if self._estado != 'en_curso':
            return self.estado_actual()
        if evento in CAUSAS_FALLO:
            self._bloquear(evento)
        elif evento == 'llegada_confirmada':
            self._estado = 'llegada_confirmada'
            self._habilitada_llegada = True
        elif evento not in ('giro_completado', 'tramo_completado'):
            raise ValueError(f'Evento no reconocido: {evento!r}')
        return self.estado_actual()

    def consumir_llegada(self, id_maniobra: str) -> Dictamen:
        """Consumir SOLO DESPUES de que el orquestador registre la llegada en DFS.

        Requiere una llamada explicita: no llama a DFS ni verifica su estado.
        """
        self._validar_id(id_maniobra)
        if self._estado != 'llegada_confirmada' or not self._habilitada_llegada:
            raise RuntimeError('No hay llegada confirmada para cerrar')
        self._ultimo_id = self._id
        self._limpiar()
        return self.estado_actual()

    def restablecer_tras_revision(self, id_maniobra: str, *,
                                 pendiente_dfs_resuelto: bool,
                                 robot_detenido_confirmado: bool) -> Dictamen:
        """Restablecimiento EXPLICITO, sin ejecutar recuperacion fisica.

        Solo cuando el orquestador resolvió la decision pendiente de DFS
        (por ejemplo, corrigio su estado desde una fuente verificada) y
        confirmó parada física. Nunca se restablece por timeout automatico.
        """
        self._validar_id(id_maniobra)
        if self._estado != 'bloqueado':
            raise RuntimeError('Solo se restablece una maniobra bloqueada')
        if not (pendiente_dfs_resuelto is True and robot_detenido_confirmado is True):
            raise RuntimeError('Se requiere resolver DFS y confirmar parada fisica')
        self._ultimo_id = self._id
        self._limpiar()
        return self.estado_actual()

    def _validar_id(self, id_maniobra: str) -> None:
        if self._id is None or id_maniobra != self._id:
            raise ValueError('Evento con identificador de maniobra inexistente o distinto')

    def _bloquear(self, causa: str) -> None:
        self._estado = 'bloqueado'
        self._causa = causa
        self._habilitada_llegada = False

    def _limpiar(self) -> None:
        self._estado = 'libre'
        self._id = None
        self._inicio = None
        self._limite = None
        self._causa = None
        self._habilitada_llegada = False
