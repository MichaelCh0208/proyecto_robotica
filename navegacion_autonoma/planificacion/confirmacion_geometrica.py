"""Opción B: comparación geométrica de salidas de una intersección.

Módulo puro: sin ROS, LiDAR ni publicaciones de velocidad. No identifica por
sí solo una ubicación: la geometría puede repetirse en cruces distintos.

Las salidas son relativas al rumbo del robot en el momento de observación:
    frente, izquierda, atras, derecha
Cada valor es True (libre), False (cerrada), None (no evaluada).
El ángulo yaw se expresa en radianes y en el mismo marco odométrico para
ambas observaciones. Se admiten solo cambios de orientación próximos a
múltiplos de 90 grados, dentro de tolerancia.
"""
from dataclasses import dataclass
import math
from typing import Optional

DIRECCIONES = ('frente', 'izquierda', 'atras', 'derecha')


def wrap(angulo: float) -> float:
    """Normaliza a [-pi, pi)."""
    return (angulo + math.pi) % (2 * math.pi) - math.pi


@dataclass(frozen=True)
class ObservacionCruce:
    yaw: float
    frente: Optional[bool] = None
    izquierda: Optional[bool] = None
    atras: Optional[bool] = None
    derecha: Optional[bool] = None

    def __post_init__(self):
        if not math.isfinite(self.yaw):
            raise ValueError('yaw debe ser finito')
        for direccion in DIRECCIONES:
            valor = getattr(self, direccion)
            if valor is not None and type(valor) is not bool:
                raise TypeError(f'{direccion} debe ser True, False o None')

    def salidas(self) -> tuple[Optional[bool], ...]:
        return tuple(getattr(self, d) for d in DIRECCIONES)


@dataclass(frozen=True)
class ResultadoGeometrico:
    estado: str  # compatible | incompatible | indeterminado
    coincidencias: int
    contradicciones: int
    giros_cuarto_vuelta: Optional[int]
    razon: str


def comparar_cruces(
    referencia: ObservacionCruce,
    nueva: ObservacionCruce,
    *,
    tolerancia_angular_grados: float = 12.0,
    minimo_comparables: int = 3,
) -> ResultadoGeometrico:
    """Compara ambas geometrías expresadas en el marco de la referencia.

    Importante: una coincidencia NO confirma identidad espacial ni pertenencia
    al mismo nodo DFS. Para asociar nodos debe añadirse posición e historial.
    """
    if not (0 <= tolerancia_angular_grados < 45):
        raise ValueError('tolerancia_angular_grados debe estar en [0, 45)')
    if not 1 <= minimo_comparables <= 4:
        raise ValueError('minimo_comparables debe estar entre 1 y 4')

    diferencia = wrap(nueva.yaw - referencia.yaw)
    cuarto = round(diferencia / (math.pi / 2))
    error = abs(wrap(diferencia - cuarto * math.pi / 2))
    if error > math.radians(tolerancia_angular_grados):
        return ResultadoGeometrico('indeterminado', 0, 0, None,
                                   'Los rumbos no difieren aproximadamente un múltiplo de 90°')

    base = referencia.salidas()
    otra = nueva.salidas()
    comparables = aciertos = contradicciones = 0
    # +yaw rota frente hacia la izquierda de la referencia.
    for i, valor in enumerate(otra):
        esperado = base[(i + cuarto) % 4]
        if valor is None or esperado is None:
            continue
        comparables += 1
        if valor == esperado:
            aciertos += 1
        else:
            contradicciones += 1
    if contradicciones:
        return ResultadoGeometrico('incompatible', aciertos, contradicciones,
                                   cuarto % 4, 'Hay salidas que se contradicen tras alinear rumbos')
    if comparables < minimo_comparables:
        return ResultadoGeometrico('indeterminado', aciertos, 0, cuarto % 4,
                                   'No hay suficientes salidas observadas en ambas visitas')
    return ResultadoGeometrico('compatible', aciertos, 0, cuarto % 4,
                               'Geometría compatible; identidad espacial todavía no confirmada')


def candidatos_geometricos(referencias: dict[str, ObservacionCruce],
                           nueva: ObservacionCruce, **kwargs) -> tuple[str, tuple[str, ...]]:
    """Criba auxiliar: devuelve estado y candidatos, nunca crea ID automáticamente.

    Estados: ninguno | unico_candidato | ambiguo.
    No resuelve ubicación; exige comprobación espacial/topológica posterior.
    """
    aceptados = tuple(clave for clave, observacion in referencias.items()
                      if comparar_cruces(observacion, nueva, **kwargs).estado == 'compatible')
    estado = 'ninguno' if not aceptados else 'unico_candidato' if len(aceptados) == 1 else 'ambiguo'
    return estado, aceptados
