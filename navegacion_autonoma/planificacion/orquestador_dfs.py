"""Coordina DFS transaccional, gestor de fallos, reconocimiento y bitácora.

CAPA DE LÓGICA: no depende de ROS, no transmite /cmd_vel, no verifica
físicamente pose/seguridad. El adaptador ROS futuro debe proporcionar eventos
reales y verificables y ejecutar las solicitudes de parada.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Optional

try:
    from .dfs_transaccional import PlanificadorDFSTransaccional, Propuesta, DecisionFinal
    from .gestion_fallos import GestorFallos, CAUSAS_FALLO
    from .registro_dfs import RegistroDFS
    from .reconocimiento_espacial import ReconocedorEspacial, Centro
    from .confirmacion_geometrica import ObservacionCruce
except ImportError:  # permite las pruebas con discover y PYTHONPATH directo
    from dfs_transaccional import PlanificadorDFSTransaccional, Propuesta, DecisionFinal
    from gestion_fallos import GestorFallos, CAUSAS_FALLO
    from registro_dfs import RegistroDFS
    from reconocimiento_espacial import ReconocedorEspacial, Centro
    from confirmacion_geometrica import ObservacionCruce


@dataclass(frozen=True)
class ResultadoOrquestacion:
    estado: str  # en_curso | bloqueado | llegada_registrada | completado
    accion: str  # ejecutar | solicitar_parada | ninguna
    detalle: str
    id_maniobra: Optional[str] = None
    propuesta: Optional[Propuesta] = None


class OrquestadorDFS:
    def __init__(self, *, radio_m: float = 0.10):
        self.dfs = PlanificadorDFSTransaccional()
        self.supervisor = GestorFallos()
        self.registro = RegistroDFS()
        self.reconocedor = ReconocedorEspacial(radio_m=radio_m)
        self._ultima_hora = 0.0
        self._raiz_registrada = False

    def _reloj(self, instante_s: float) -> float:
        if (isinstance(instante_s, bool) or not isinstance(instante_s, (int, float))
                or not math.isfinite(instante_s) or instante_s < self._ultima_hora):
            raise ValueError('Se requiere tiempo monótono, finito y no negativo')
        return float(instante_s)

    def _actualizar_reloj(self, instante_s: float) -> None:
        self._ultima_hora = instante_s

    def registrar_raiz(self, id_nodo: str, salidas, centro: Centro,
                       geometria: ObservacionCruce, *, tiempo_s: float) -> None:
        t = self._reloj(tiempo_s)
        if self._raiz_registrada:
            raise RuntimeError('La raíz ya fue registrada')
        if not isinstance(centro, Centro) or not isinstance(geometria, ObservacionCruce):
            raise TypeError('El centro y la observación geométrica deben estar validados')
        # Al registrar la raíz todavía no existe una decisión pendiente.
        self.dfs.registrar_raiz(id_nodo, salidas)
        self.reconocedor.registrar(id_nodo, centro, geometria)
        self.registro.registrar('nodo_nuevo_registrado', t, nodo=id_nodo,
                               x=centro.x, y=centro.y, detalle='raiz')
        self._raiz_registrada = True
        self._actualizar_reloj(t)

    def proponer(self, *, tiempo_s: float, limite_s: float) -> ResultadoOrquestacion:
        t = self._reloj(tiempo_s)
        if not self._raiz_registrada:
            raise RuntimeError('Primero se debe registrar la raíz')
        if self.supervisor.estado != 'libre':
            raise RuntimeError('Existe una maniobra supervisada o un bloqueo')
        propuesta = self.dfs.proponer()
        if isinstance(propuesta, DecisionFinal):
            self.registro.registrar('exploracion_finalizada', t, nodo=propuesta.nodo)
            self._actualizar_reloj(t)
            return ResultadoOrquestacion('completado','ninguna','Exploración DFS completa')
        try:
            self.supervisor.iniciar(propuesta.id_maniobra, t, limite_s)
        except Exception:
            # La maniobra no ha sido ordenada al controlador; cancelación segura.
            self.dfs.descartar_sin_movimiento(propuesta.id_maniobra,
                no_hubo_desplazamiento=True, robot_detenido=True)
            raise
        self.registro.registrar('decision_dfs', t, nodo=propuesta.origen,
            id_maniobra=propuesta.id_maniobra, decision=propuesta.tipo, salida=propuesta.salida)
        self.registro.registrar('maniobra_iniciada', t, origen=propuesta.origen,
            id_maniobra=propuesta.id_maniobra, decision=propuesta.tipo,
            salida=propuesta.salida, detalle='Orden pendiente de ejecución externa')
        self._actualizar_reloj(t)
        return ResultadoOrquestacion('en_curso', 'ejecutar',
            'Propuesta reservada: el controlador externo deberá ejecutar y confirmar',
            propuesta.id_maniobra, propuesta)

    def evento_parcial(self, id_maniobra: str, evento: str, *, tiempo_s: float) -> ResultadoOrquestacion:
        t = self._reloj(tiempo_s)
        if evento not in ('giro_completado','tramo_completado'):
            raise ValueError('Solo se admiten eventos parciales de giro o tramo')
        dictamen = self.supervisor.notificar(id_maniobra, evento, ahora_s=t)
        if dictamen.estado == 'bloqueado':
            return self._sincronizar_bloqueo(id_maniobra, t, dictamen.razon)
        self.registro.registrar('maniobra_parcial', t, id_maniobra=id_maniobra, detalle=evento)
        self._actualizar_reloj(t)
        return ResultadoOrquestacion('en_curso','ninguna','Evento parcial; no confirma llegada',id_maniobra)

    def verificar_tiempo(self, id_maniobra: str, *, tiempo_s: float) -> ResultadoOrquestacion:
        t = self._reloj(tiempo_s)
        dictamen = self.supervisor.verificar_tiempo(id_maniobra, t)
        if dictamen.estado == 'bloqueado':
            return self._sincronizar_bloqueo(id_maniobra, t, dictamen.razon)
        self._actualizar_reloj(t)
        return ResultadoOrquestacion('en_curso','ninguna','Dentro del plazo',id_maniobra)

    def _sincronizar_bloqueo(self, id_maniobra: str, t: float, causa: str) -> ResultadoOrquestacion:
        if self.dfs.bloqueo is None:
            self.dfs.bloquear(id_maniobra, causa)
            self.registro.registrar('maniobra_bloqueada', t, id_maniobra=id_maniobra, detalle=causa)
            self.registro.registrar('parada_solicitada', t, id_maniobra=id_maniobra,
                                   detalle='El controlador ROS debe detener al robot')
        self._actualizar_reloj(t)
        return ResultadoOrquestacion('bloqueado','solicitar_parada',causa,id_maniobra)

    def fallar(self, id_maniobra: str, causa: str, *, tiempo_s: float) -> ResultadoOrquestacion:
        if causa not in CAUSAS_FALLO:
            raise ValueError('Causa de fallo desconocida')
        t = self._reloj(tiempo_s)
        dictamen = self.supervisor.notificar(id_maniobra, causa, ahora_s=t)
        return self._sincronizar_bloqueo(id_maniobra, t, dictamen.razon)

    def confirmar_llegada(self, id_maniobra: str, id_nodo: str, salidas,
                          salida_regreso: str, centro: Centro,
                          geometria: ObservacionCruce, *, tiempo_s: float,
                          controlador_confirma_llegada: bool,
                          robot_detenido_confirmado: bool) -> ResultadoOrquestacion:
        """Acepta SOLO datos externos de llegada real y segura.

        Antes de mutar DFS: verifica ID, plazo, geometría, localización e identidad.
        Un destino conocido debe coincidir con el id reconocido; un destino nuevo
        requiere un ID explícito. Los casos dudosos bloquean la maniobra.
        """
        t = self._reloj(tiempo_s)
        p = self.dfs.pendiente
        if p is None or p.id_maniobra != id_maniobra:
            raise ValueError('No existe la propuesta DFS de esta maniobra')
        if self.supervisor.estado != 'en_curso':
            raise RuntimeError('El supervisor no está esperando una llegada')
        if not isinstance(centro, Centro) or not isinstance(geometria, ObservacionCruce):
            raise TypeError('Centro y geometría deben ser observaciones válidas')
        if controlador_confirma_llegada is not True or robot_detenido_confirmado is not True:
            raise RuntimeError('Se exige confirmación de llegada y reposo del controlador')

        dictamen = self.supervisor.verificar_tiempo(id_maniobra, t)
        if dictamen.estado == 'bloqueado':
            return self._sincronizar_bloqueo(id_maniobra,t,dictamen.razon)

        asociacion = self.reconocedor.asociar(centro, geometria,
                                            nodo_esperado=p.destino_esperado)
        valido = ((asociacion.estado == 'conocido' and asociacion.id_nodo == id_nodo)
                  or (asociacion.estado == 'nuevo_candidato'
                      and p.tipo == 'explorar' and id_nodo not in self.dfs.nodos))
        if not valido:
            causa = ('cruce_ambiguo' if asociacion.estado == 'ambiguo' else
                     'geometria_incompatible' if asociacion.estado == 'incompatible' else
                     'identidad_indeterminada')
            return self.fallar(id_maniobra, causa, tiempo_s=t)

        # Validación anticipada de identificadores y salida de regreso.
        # Las excepciones NO confirman llegada y mantienen la transacción.
        salidas = tuple(salidas)
        self.dfs._validar_nodo(id_nodo, salidas, salida_regreso)
        if salida_regreso is None:
            raise ValueError('Se requiere salida de regreso')
        if p.tipo in ('retroceder','retornar_ciclo') and id_nodo != p.destino_esperado:
            raise ValueError('Destino contrario al historial DFS')

        self.supervisor.notificar(id_maniobra,'llegada_confirmada',ahora_s=t)
        self.dfs.confirmar_llegada(id_maniobra,id_nodo,salidas,salida_regreso,confirmada=True)
        # La llegada ya está aplicada en DFS; el registro de la nueva identidad
        # se hace solo ahora, no durante una detección tentativa.
        es_nuevo = asociacion.estado == 'nuevo_candidato'
        if es_nuevo:
            self.reconocedor.registrar(id_nodo,centro,geometria)
            self.registro.registrar('nodo_nuevo_registrado',t,nodo=id_nodo,x=centro.x,y=centro.y)
        else:
            self.registro.registrar('nodo_reconocido',t,nodo=id_nodo,x=centro.x,y=centro.y)
        self.registro.registrar('llegada_confirmada_controlador',t,
            id_maniobra=id_maniobra,destino=id_nodo)
        self.registro.registrar('llegada_registrada_dfs',t,
            origen=p.origen,destino=id_nodo,id_maniobra=id_maniobra,
            decision=p.tipo,salida=p.salida)
        self.supervisor.consumir_llegada(id_maniobra)
        self._actualizar_reloj(t)
        return ResultadoOrquestacion('llegada_registrada','ninguna',
                                    'Llegada confirmada y registrada',id_maniobra)

    def guardar_evidencias(self, carpeta: str | Path) -> tuple[Path,Path,Path]:
        carpeta = Path(carpeta)
        return (self.registro.guardar_jsonl(carpeta/'eventos.jsonl'),
                self.registro.guardar_csv(carpeta/'eventos.csv'),
                self.registro.guardar_svg(carpeta/'grafo.svg'))
