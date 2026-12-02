"""Planificador DFS incremental, sin ROS ni control de motores.

Esta capa decide salidas y retrocesos; NO reconoce intersecciones, NO
identifica nodos, NO convierte salidas en giros, NO garantiza seguridad.

Contrato importante: `id_nodo` debe ser una identidad topologica estable
entre visitas; `salidas` son etiquetas estables DENTRO de ese nodo (no tienen
que coincidir con las del otro extremo). El controlador debe proporcionar
`salida_regreso`, es decir, por donde se vuelve al nodo anterior.
"""
from dataclasses import dataclass, field
from typing import Optional


@dataclass(frozen=True)
class Decision:
    tipo: str  # explorar | retroceder | retornar_ciclo | completado
    salida: Optional[str] = None
    nodo: Optional[str] = None


@dataclass
class Nodo:
    identificador: str
    salidas: tuple[str, ...]
    usadas: set[str] = field(default_factory=set)
    padre: Optional[str] = None
    salida_regreso: Optional[str] = None


class PlanificadorDFS:
    def __init__(self):
        self.nodos: dict[str, Nodo] = {}
        self.pila: list[str] = []
        self.pendiente: Optional[Decision] = None
        self._regreso_ciclo: Optional[str] = None

    def llegada(self, id_nodo: str, salidas, salida_regreso: Optional[str] = None) -> None:
        """Notificar una llegada ya confirmada por el controlador de navegación.

        No mueve el robot. Se prohíbe decidir otra salida mientras exista una
        decisión pendiente sin llegada confirmada.
        """
        salidas = tuple(salidas)
        if not id_nodo or len(set(salidas)) != len(salidas):
            raise ValueError('Identificador vacío o salidas repetidas')
        if salida_regreso is not None and salida_regreso not in salidas:
            raise ValueError('La salida de regreso debe existir en el nodo')
        if self.pendiente is None:
            if self.pila:
                raise RuntimeError('Llegada sin movimiento pendiente')
            if salida_regreso is not None:
                raise ValueError('La raíz no debe tener una salida de regreso')
            self.nodos[id_nodo] = Nodo(id_nodo, salidas)
            self.pila.append(id_nodo)
            return

        movimiento = self.pendiente
        self.pendiente = None
        if movimiento.tipo == 'retroceder':
            if not self.pila or self.pila[-1] != id_nodo:
                raise RuntimeError('El retroceso no llegó al padre esperado')
            if salida_regreso is not None:
                self.nodos[id_nodo].usadas.add(salida_regreso)
            return
        if movimiento.tipo == 'retornar_ciclo':
            if not self.pila or self.pila[-1] != id_nodo:
                raise RuntimeError('El cierre de ciclo no regresó a su origen')
            if salida_regreso is not None:
                self.nodos[id_nodo].usadas.add(salida_regreso)
            return
        if movimiento.tipo != 'explorar':
            raise RuntimeError('Movimiento desconocido')
        if salida_regreso is None:
            raise ValueError('Una llegada por exploración requiere salida de regreso')
        if id_nodo in self.nodos:
            if self.nodos[id_nodo].salidas != salidas:
                raise RuntimeError('Identidad de nodo inconsistente')
            self.nodos[id_nodo].usadas.add(salida_regreso)
            self._regreso_ciclo = salida_regreso
            return
        self.nodos[id_nodo] = Nodo(id_nodo, salidas, {salida_regreso}, movimiento.nodo, salida_regreso)
        self.pila.append(id_nodo)

    def decidir(self) -> Decision:
        if self.pendiente is not None:
            raise RuntimeError('Antes de decidir de nuevo, confirme la llegada')
        if not self.pila:
            raise RuntimeError('Primero registre la raíz')
        if self._regreso_ciclo is not None:
            salida = self._regreso_ciclo
            self._regreso_ciclo = None
            decision = Decision('retornar_ciclo', salida, self.pila[-1])
            self.pendiente = decision
            return decision
        actual = self.nodos[self.pila[-1]]
        for salida in actual.salidas:
            if salida not in actual.usadas:
                actual.usadas.add(salida)
                decision = Decision('explorar', salida, actual.identificador)
                self.pendiente = decision
                return decision
        if actual.padre is None:
            return Decision('completado', None, actual.identificador)
        self.pila.pop()
        decision = Decision('retroceder', actual.salida_regreso, actual.identificador)
        self.pendiente = decision
        return decision
