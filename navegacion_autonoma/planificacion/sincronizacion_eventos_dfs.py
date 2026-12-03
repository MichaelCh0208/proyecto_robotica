"""Comprobación pura de receptores de eventos DFS (sin ROS en importación)."""

RECEPTORES_OBLIGATORIOS = frozenset({
    ('/', 'monitor_geometria_raiz_dfs'),
    ('/', 'monitor_llegada_ros_dfs'),
})

def receptores_listos(endpoints) -> bool:
    """Exige ambos nombres únicos de nodos, no solo dos suscripciones.

    ROS 2 proporciona TopicEndpointInfo con node_namespace y node_name.
    El descubrimiento no acredita entrega ni identidad criptográfica.
    """
    encontrados = set()
    for endpoint in endpoints:
        nombre = getattr(endpoint, 'node_name', None)
        espacio = getattr(endpoint, 'node_namespace', None)
        if not isinstance(nombre, str) or not isinstance(espacio, str):
            continue
        if (espacio, nombre) in RECEPTORES_OBLIGATORIOS:
            encontrados.add((espacio, nombre))
    return RECEPTORES_OBLIGATORIOS.issubset(encontrados)


def validar_reserva_antes_de_mover(datos, id_maniobra: str, ahora: float,
                                  tiempo_maximo: float, margen_s: float = 2.0) -> float:
    """Rechaza reservas DFS ausentes, incompatibles o sin plazo suficiente.

    Requiere reloj monotónico en la misma máquina y sesión de sistema.
    Devuelve los segundos disponibles tras reservar el tiempo de seguridad.
    """
    import math
    if not isinstance(datos, dict):
        raise ValueError('Reserva inválida')
    if datos.get('tipo') != 'reserva_s_n0' or datos.get('estado') != 'pendiente':
        raise ValueError('La reserva DFS no está pendiente')
    if datos.get('id_maniobra') != id_maniobra:
        raise ValueError('ID de maniobra distinto al reservado')
    if datos.get('origen') != 'S' or datos.get('destino') != 'N0':
        raise ValueError('La reserva no corresponde a S -> N0')
    inicio = datos.get('instante_reserva_monotonico')
    plazo = datos.get('plazo_maniobra_s')
    valores = (inicio, plazo, ahora, tiempo_maximo, margen_s)
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
           for v in valores):
        raise ValueError('Tiempo de reserva inválido')
    if inicio <= 0 or plazo <= 0 or tiempo_maximo <= 0 or margen_s < 0 or ahora < inicio:
        raise ValueError('Reloj o tiempos de reserva inválidos')
    restante = inicio + plazo - ahora
    if restante < tiempo_maximo + margen_s:
        raise ValueError(f'Reserva vencida o insuficiente: quedan {restante:.1f} s')
    return restante
