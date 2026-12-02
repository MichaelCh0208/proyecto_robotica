"""Asociación CONSERVADORA de centros odométricos con nodos DFS existentes.

Módulo puro de planificación: no importa ROS, no mueve el robot, no crea
identidades automáticamente y no actualiza el planificador DFS.

- Coordenadas de centros en el MISMO marco odométrico (metros).
- La geometría se compara con confirmacion_geometrica.comparar_cruces.
- Un radio fijo no corrige la deriva odométrica acumulada.
- Un historial topológico explícito puede desambiguar SOLO si el nodo
  esperado satisface también la proximidad y la geometría.
"""
from dataclasses import dataclass
import math
from typing import Optional

try:
    from .confirmacion_geometrica import ObservacionCruce, comparar_cruces
except ImportError:
    from confirmacion_geometrica import ObservacionCruce, comparar_cruces


@dataclass(frozen=True)
class Centro:
    x: float
    y: float

    def __post_init__(self):
        if not (math.isfinite(self.x) and math.isfinite(self.y)):
            raise ValueError('El centro odometrico debe tener coordenadas finitas')

    def distancia(self, otro: 'Centro') -> float:
        return math.hypot(self.x - otro.x, self.y - otro.y)


@dataclass(frozen=True)
class CruceRegistrado:
    id_nodo: str
    centro: Centro
    geometria: ObservacionCruce


@dataclass(frozen=True)
class ResultadoAsociacion:
    estado: str  # conocido | nuevo_candidato | ambiguo | incompatible | indeterminado
    id_nodo: Optional[str]
    candidatos: tuple[str, ...]
    razon: str


class ReconocedorEspacial:
    """Registro en memoria; la persistencia se añadirá en la opción I.

    `nodo_esperado` procede de una transición topológica previamente confirmada
    por el controlador, NO de una conjetura creada por este módulo.
    """

    def __init__(self, radio_m: float = 0.10, *, tolerancia_angular_grados: float = 12.0,
                 minimo_comparables: int = 3):
        if not math.isfinite(radio_m) or radio_m <= 0:
            raise ValueError('radio_m debe ser positivo y finito')
        if not (0 <= tolerancia_angular_grados < 45):
            raise ValueError('tolerancia_angular_grados debe estar en [0,45)')
        if not 1 <= minimo_comparables <= 4:
            raise ValueError('minimo_comparables debe estar entre 1 y 4')
        self.radio_m = radio_m
        self.tolerancia_angular_grados = tolerancia_angular_grados
        self.minimo_comparables = minimo_comparables
        self._nodos: dict[str, CruceRegistrado] = {}

    @property
    def nodos(self) -> tuple[CruceRegistrado, ...]:
        return tuple(self._nodos.values())

    def registrar(self, id_nodo: str, centro: Centro, geometria: ObservacionCruce) -> None:
        """Registro explícito inicial de un centro validado externamente.

        No debe invocarse mientras haya una decisión pendiente sin llegada
        confirmada. Un centro próximo a otro registrado exige revisión humana
        o una regla topológica adicional; no se crea una identidad automática.
        """
        if not id_nodo or not id_nodo.strip():
            raise ValueError('id_nodo no puede ser vacio')
        if id_nodo in self._nodos:
            raise ValueError('El identificador ya existe')
        if not isinstance(centro, Centro) or not isinstance(geometria, ObservacionCruce):
            raise TypeError('Se requieren Centro y ObservacionCruce')
        for anterior in self._nodos.values():
            if centro.distancia(anterior.centro) <= self.radio_m:
                raise ValueError('Centro dentro de la envolvente de un nodo existente')
        self._nodos[id_nodo] = CruceRegistrado(id_nodo, centro, geometria)

    def asociar(self, centro: Centro, geometria: ObservacionCruce, *,
               nodo_esperado: Optional[str] = None) -> ResultadoAsociacion:
        """Devuelve diagnóstico SIN registrar nodos ni confirmar llegada DFS."""
        if not isinstance(centro, Centro) or not isinstance(geometria, ObservacionCruce):
            raise TypeError('Se requieren Centro y ObservacionCruce')
        if nodo_esperado is not None and nodo_esperado not in self._nodos:
            return ResultadoAsociacion('indeterminado', None, (),
                                       'El nodo esperado no esta registrado')

        cercanos = tuple(n for n in self._nodos.values()
                         if centro.distancia(n.centro) <= self.radio_m)
        if not cercanos:
            if nodo_esperado is not None:
                return ResultadoAsociacion('indeterminado', None, (),
                                           'El nodo esperado queda fuera del radio; posible deriva o error de centro')
            return ResultadoAsociacion('nuevo_candidato', None, (),
                                       'No hay centros registrados dentro del radio; aun no se crea ID')

        compatibles, indeterminados, incompatibles = [], [], []
        for n in cercanos:
            resultado = comparar_cruces(n.geometria, geometria,
                                        tolerancia_angular_grados=self.tolerancia_angular_grados,
                                        minimo_comparables=self.minimo_comparables)
            if resultado.estado == 'compatible':
                compatibles.append(n.id_nodo)
            elif resultado.estado == 'indeterminado':
                indeterminados.append(n.id_nodo)
            else:
                incompatibles.append(n.id_nodo)
        todos = tuple(n.id_nodo for n in cercanos)

        if nodo_esperado is not None:
            if nodo_esperado not in todos:
                return ResultadoAsociacion('indeterminado', None, todos,
                                           'Hay centros proximos, pero no coincide el nodo esperado por el historial')
            if nodo_esperado in incompatibles:
                return ResultadoAsociacion('incompatible', None, todos,
                                           'La geometria contradice al nodo esperado')
            if nodo_esperado in indeterminados:
                return ResultadoAsociacion('indeterminado', None, todos,
                                           'Falta evidencia geometrica para el nodo esperado')
            return ResultadoAsociacion('conocido', nodo_esperado, todos,
                                       'Proximidad, geometria e historial esperado compatibles')

        if len(compatibles) == 1 and not indeterminados:
            return ResultadoAsociacion('conocido', compatibles[0], todos,
                                       'Unico candidato espacial y geometricamente compatible')
        if len(compatibles) > 1 or (compatibles and indeterminados):
            return ResultadoAsociacion('ambiguo', None, todos,
                                       'Hay mas de una identidad posible; se requiere historial')
        if indeterminados:
            return ResultadoAsociacion('indeterminado', None, todos,
                                       'Las observaciones no bastan para identificar el centro')
        return ResultadoAsociacion('incompatible', None, todos,
                                   'Los centros son proximos, pero las geometrías se contradicen')
