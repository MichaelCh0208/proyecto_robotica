"""Comprobaciones pasivas para preparar la integración DFS con ROS 2.

No depende de rclpy y no publica comandos. Analiza muestras y publicadores
observados, pero NO certifica la seguridad física de ninguna maniobra.
"""
from dataclasses import dataclass
from math import isfinite
from typing import Optional, Sequence

TIPO_CMD = 'geometry_msgs/msg/TwistStamped'


@dataclass(frozen=True)
class Diagnostico:
    apto_lecturas: bool
    apto_exclusividad: bool
    observaciones: tuple[str, ...]
    publicadores_cmd_vel: int

    @property
    def apto_preflight(self) -> bool:
        return self.apto_lecturas and self.apto_exclusividad


def scan_valido(ranges: Sequence[float], range_min: float,
                range_max: float, angle_increment: float) -> bool:
    """Comprueba estructura, sin confundir lecturas infinitas con paredes."""
    if not (isfinite(range_min) and isfinite(range_max) and
            isfinite(angle_increment)):
        return False
    if range_min < 0 or range_max <= range_min or angle_increment <= 0:
        return False
    if len(ranges) < 2:
        return False
    # Inf significa falta de retorno; NaN no aporta medida útil.
    try:
        return all((isfinite(float(r)) or float(r) == float('inf'))
                   for r in ranges)
    except (TypeError, ValueError, OverflowError):
        return False


def odom_valida(x: float, y: float, yaw_q: Sequence[float],
                 vx: float, wz: float) -> bool:
    """Validación estructural mínima de la muestra odométrica."""
    try:
        vals = [float(x), float(y), float(vx), float(wz)]
        q = [float(t) for t in yaw_q]
    except (TypeError, ValueError, OverflowError):
        return False
    if len(q) != 4 or not all(isfinite(v) for v in vals + q):
        return False
    norm2 = sum(t*t for t in q)
    return 0.5 < norm2 < 1.5


def diagnosticar(*, tiempo_actual: float,
                ultimo_scan: Optional[float],
                ultimo_odom: Optional[float],
                scan_correcto: bool, odom_correcta: bool,
                tipos_publicadores_cmd: Sequence[str],
                max_edad_scan: float = 0.8, max_edad_odom: float = 0.8) -> Diagnostico:
    """Revisión sin efectos secundarios: jamás habilita movimiento por sí sola."""
    if not (isfinite(tiempo_actual) and max_edad_scan > 0 and max_edad_odom > 0):
        raise ValueError('tiempo o tolerancia inválidos')
    problemas = []
    for nombre, ultimo, bueno, max_edad in (
        ('/scan', ultimo_scan, scan_correcto, max_edad_scan),
        ('/odom', ultimo_odom, odom_correcta, max_edad_odom),
    ):
        if ultimo is None or not bueno:
            problemas.append(f'{nombre}: sin muestra válida')
        elif not isfinite(ultimo) or ultimo > tiempo_actual or tiempo_actual - ultimo > max_edad + 1e-9:
            problemas.append(f'{nombre}: muestra desactualizada')
    n = len(tipos_publicadores_cmd)
    if n > 1:
        problemas.append('/cmd_vel: varios publicadores detectados; NO ejecutar --mover')
    if any(t != TIPO_CMD for t in tipos_publicadores_cmd):
        problemas.append('/cmd_vel: tipo diferente de TwistStamped')
    if n == 1 and tipos_publicadores_cmd[0] == TIPO_CMD:
        problemas.append('/cmd_vel: hay un publicador; verificar que sea el único controlador activo')
    return Diagnostico(
        apto_lecturas=not any(p.startswith('/scan:') or p.startswith('/odom:') for p in problemas),
        apto_exclusividad=(n <= 1 and all(t == TIPO_CMD for t in tipos_publicadores_cmd)),
        observaciones=tuple(problemas),
        publicadores_cmd_vel=n,
    )
