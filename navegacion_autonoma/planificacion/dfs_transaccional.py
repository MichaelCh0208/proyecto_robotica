"""Planificación DFS transaccional, independiente de ROS.

La selección NO modifica las marcas de visita ni la pila. Solo una llegada
confirmada, con identidad y salida de regreso verificadas, aplica los cambios.

No interpreta telemetría, no mueve el robot, no confirma seguridad y no
realiza reintentos físicos. Los bloqueos requieren intervención externa.
"""
from __future__ import annotations
from dataclasses import dataclass, field
from typing import Optional


@dataclass(frozen=True)
class Propuesta:
    id_maniobra: str
    tipo: str  # explorar | retroceder | retornar_ciclo
    origen: str
    salida: str
    destino_esperado: Optional[str] = None


@dataclass(frozen=True)
class DecisionFinal:
    tipo: str  # completado
    nodo: str


@dataclass
class NodoDFS:
    identificador: str
    salidas: tuple[str, ...]
    usadas: set[str] = field(default_factory=set)
    padre: Optional[str] = None
    salida_regreso: Optional[str] = None


class PlanificadorDFSTransaccional:
    def __init__(self):
        self.nodos: dict[str, NodoDFS] = {}
        self.pila: list[str] = []
        self.pendiente: Optional[Propuesta] = None
        self.bloqueo: Optional[str] = None
        self._retorno_ciclo: Optional[str] = None
        self._nodo_ciclo: Optional[str] = None
        self._identificadores: set[str] = set()
        self._secuencia = 0

    @staticmethod
    def _validar_nodo(id_nodo, salidas, salida_regreso):
        if not isinstance(id_nodo, str) or not id_nodo.strip():
            raise ValueError('Identidad de nodo inválida')
        elementos = tuple(salidas)
        if (not elementos or any(not isinstance(s, str) or not s.strip() for s in elementos)
                or len(set(elementos)) != len(elementos)):
            raise ValueError('Salidas vacías, repetidas o inválidas')
        if salida_regreso is not None and salida_regreso not in elementos:
            raise ValueError('Salida de regreso no existe en el nodo')
        return elementos

    def registrar_raiz(self, id_nodo: str, salidas) -> None:
        if self.nodos or self.pila or self.pendiente:
            raise RuntimeError('La raíz ya está registrada')
        salidas = self._validar_nodo(id_nodo, salidas, None)
        self.nodos[id_nodo] = NodoDFS(id_nodo, salidas)
        self.pila.append(id_nodo)

    def proponer(self) -> Propuesta | DecisionFinal:
        if self.bloqueo is not None:
            raise RuntimeError('Planificación bloqueada: '+self.bloqueo)
        if self.pendiente is not None:
            raise RuntimeError('Existe una maniobra pendiente')
        if not self.pila:
            raise RuntimeError('Registre primero la raíz')
        actual = self.nodos[self._nodo_ciclo or self.pila[-1]]
        if self._retorno_ciclo is not None:
            tipo, salida, destino = 'retornar_ciclo', self._retorno_ciclo, self.pila[-1]
        else:
            sin_usar = next((s for s in actual.salidas if s not in actual.usadas), None)
            if sin_usar is not None:
                tipo, salida, destino = 'explorar', sin_usar, None
            elif actual.padre is not None:
                tipo, salida, destino = 'retroceder', actual.salida_regreso, actual.padre
            else:
                return DecisionFinal('completado', actual.identificador)
        self._secuencia += 1
        id_maniobra = f'dfs-{self._secuencia:06d}'
        self._identificadores.add(id_maniobra)
        self.pendiente = Propuesta(id_maniobra, tipo, actual.identificador, salida, destino)
        return self.pendiente

    def confirmar_llegada(self, id_maniobra: str, id_nodo: str, salidas,
                         salida_regreso: Optional[str], *, confirmada: bool) -> None:
        """Aplicar una llegada validada por el controlador y por la asociación de nodos.

        `confirmada` tiene que provenir del orquestador tras comprobar identidad,
        reposo y seguridad; no se infiere a partir de la posición ni del giro.
        """
        if self.bloqueo is not None:
            raise RuntimeError('No aceptar llegadas durante un bloqueo')
        p = self._validar_pendiente(id_maniobra)
        if confirmada is not True:
            raise RuntimeError('Se requiere confirmación externa explícita')
        salidas = self._validar_nodo(id_nodo, salidas, salida_regreso)
        if salida_regreso is None:
            raise ValueError('La llegada debe incluir la salida de regreso')
        existente = self.nodos.get(id_nodo)
        if existente is not None and existente.salidas != salidas:
            raise RuntimeError('Geometría o identidad de nodo inconsistente')
        if p.tipo in ('retroceder', 'retornar_ciclo'):
            if id_nodo != p.destino_esperado or existente is None:
                raise RuntimeError('Llegada a nodo diferente al esperado')
            if p.tipo == 'retroceder' and (len(self.pila)<2 or self.pila[-2]!=id_nodo):
                raise RuntimeError('Pila DFS inconsistente con retroceso')
            if p.tipo == 'retornar_ciclo' and (self._retorno_ciclo != p.salida or self._nodo_ciclo != p.origen):
                raise RuntimeError('Salida de retorno de ciclo inconsistente')
        elif p.tipo == 'explorar' and existente is not None and id_nodo == p.origen:
            raise RuntimeError('No se confirmó una transición fuera del nodo origen')

        # Todas las validaciones preceden a la primera mutación.
        origen = self.nodos[p.origen]
        if p.tipo == 'explorar':
            origen.usadas.add(p.salida)
            if existente is None:
                self.nodos[id_nodo] = NodoDFS(id_nodo, salidas, {salida_regreso},
                                              p.origen, salida_regreso)
                self.pila.append(id_nodo)
            else:
                existente.usadas.add(salida_regreso)
                self._retorno_ciclo = salida_regreso
                self._nodo_ciclo = id_nodo
        elif p.tipo == 'retroceder':
            self.pila.pop()
            existente.usadas.add(salida_regreso)
        elif p.tipo == 'retornar_ciclo':
            existente.usadas.add(salida_regreso)
            self._retorno_ciclo = None
            self._nodo_ciclo = None
        self.pendiente = None

    def bloquear(self, id_maniobra: str, causa: str) -> None:
        self._validar_pendiente(id_maniobra)
        if not isinstance(causa, str) or not causa.strip():
            raise ValueError('Se requiere causa de bloqueo')
        self.bloqueo = causa

    def descartar_sin_movimiento(self, id_maniobra: str, *,
                                no_hubo_desplazamiento: bool,
                                robot_detenido: bool) -> None:
        """Única cancelación simple segura: confirmar que NO ocurrió desplazamiento.

        Ante movimiento parcial, NO usar este método: el operador debe resolver
        la localización y registrar explícitamente una nueva raíz o recuperación.
        """
        self._validar_pendiente(id_maniobra)
        if no_hubo_desplazamiento is not True or robot_detenido is not True:
            raise RuntimeError('Cancelación exige no movimiento y reposo verificados')
        self.pendiente = None
        self.bloqueo = None
        # _retorno_ciclo se conserva para poder proponer la misma devolución.

    def _validar_pendiente(self, id_maniobra: str) -> Propuesta:
        if self.pendiente is None or self.pendiente.id_maniobra != id_maniobra:
            raise ValueError('ID de maniobra ausente o diferente')
        return self.pendiente
