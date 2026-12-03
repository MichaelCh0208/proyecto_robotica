"""Opcion I: bitacora DFS independiente de ROS, solo diagnóstica.

Nunca llama a PlanificadorDFS ni a GestorFallos. Una conexion se dibuja
exclusivamente tras un evento 'llegada_registrada_dfs' emitido por el
orquestador DESPUES de aceptar una llegada real en DFS.
"""
from __future__ import annotations

import csv
import json
import math
import os
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Optional
from xml.sax.saxutils import escape

TIPOS = frozenset({
    'cruce_observado', 'nodo_reconocido', 'nodo_nuevo_registrado',
    'decision_dfs', 'maniobra_iniciada', 'maniobra_parcial',
    'llegada_confirmada_controlador', 'llegada_registrada_dfs',
    'maniobra_bloqueada', 'parada_solicitada', 'parada_confirmada',
    'exploracion_finalizada',
})
CAMPOS = ('numero', 'tiempo_s', 'tipo', 'nodo', 'origen', 'destino',
          'id_maniobra', 'decision', 'salida', 'x', 'y', 'detalle')


def _texto(valor, campo, obligatorio=False):
    if valor is None and not obligatorio:
        return None
    if not isinstance(valor, str) or not valor.strip():
        raise ValueError(f'{campo}: texto no vacio requerido')
    if len(valor) > 256:
        raise ValueError(f'{campo}: demasiado largo')
    return valor


def _numero(valor, campo):
    if valor is None:
        return None
    if isinstance(valor, bool) or not isinstance(valor, (int, float)) or not math.isfinite(valor):
        raise ValueError(f'{campo} debe ser finito')
    return float(valor)


@dataclass(frozen=True)
class Evento:
    numero: int
    tiempo_s: float
    tipo: str
    nodo: Optional[str] = None
    origen: Optional[str] = None
    destino: Optional[str] = None
    id_maniobra: Optional[str] = None
    decision: Optional[str] = None
    salida: Optional[str] = None
    x: Optional[float] = None
    y: Optional[float] = None
    detalle: Optional[str] = None


class RegistroDFS:
    """Mantiene bitacora y exporta eventos; no autoriza maniobras.

    Las llegadas registradas requieren un evento de controlador previo y
    un ID de maniobra único, para evitar dibujar recorridos prematuros.
    Esta comprobación protege el registro, no certifica seguridad física:
    el orquestador es responsable de la autenticidad de los eventos.
    """

    def __init__(self):
        self.eventos: list[Evento] = []
        self._abiertas: set[str] = set()
        self._confirmadas: set[str] = set()
        self._cerradas: set[str] = set()
        self._bloqueadas: set[str] = set()
        self._nodos: set[str] = set()

    def registrar(self, tipo: str, tiempo_s: float, *, nodo=None, origen=None,
                  destino=None, id_maniobra=None, decision=None, salida=None,
                  x=None, y=None, detalle=None) -> Evento:
        if tipo not in TIPOS:
            raise ValueError(f'Tipo de evento desconocido: {tipo!r}')
        tiempo = _numero(tiempo_s, 'tiempo_s')
        if tiempo is None or tiempo < 0:
            raise ValueError('tiempo_s debe ser no negativo')
        if self.eventos and tiempo < self.eventos[-1].tiempo_s:
            raise ValueError('El tiempo de registro no debe retroceder')
        campos = dict(nodo=_texto(nodo, 'nodo'), origen=_texto(origen, 'origen'),
                      destino=_texto(destino, 'destino'),
                      id_maniobra=_texto(id_maniobra, 'id_maniobra'),
                      decision=_texto(decision, 'decision'), salida=_texto(salida, 'salida'),
                      x=_numero(x, 'x'), y=_numero(y, 'y'), detalle=_texto(detalle, 'detalle'))
        if (campos['x'] is None) != (campos['y'] is None):
            raise ValueError('x e y deben proporcionarse juntas')
        mid = campos['id_maniobra']
        if tipo == 'maniobra_iniciada':
            if mid is None or mid in self._abiertas or mid in self._cerradas:
                raise ValueError('La maniobra requiere ID nuevo')
            self._abiertas.add(mid)
        elif tipo == 'llegada_confirmada_controlador':
            if mid is None or mid not in self._abiertas or mid in self._bloqueadas:
                raise ValueError('No hay maniobra activa para confirmar')
            if mid in self._confirmadas:
                raise ValueError('Confirmacion duplicada')
            self._confirmadas.add(mid)
        elif tipo == 'llegada_registrada_dfs':
            if mid is None or mid not in self._confirmadas or mid in self._cerradas:
                raise ValueError('Falta confirmacion previa del controlador')
            if campos['origen'] is None or campos['destino'] is None:
                raise ValueError('La arista requiere origen y destino')
            if campos['origen'] == campos['destino']:
                raise ValueError('No registrar un recorrido con origen igual a destino')
            self._abiertas.remove(mid)
            self._confirmadas.remove(mid)
            self._cerradas.add(mid)
        elif tipo == 'maniobra_bloqueada':
            if mid is None or mid not in self._abiertas or mid in self._bloqueadas:
                raise ValueError('No hay maniobra activa para bloquear')
            self._bloqueadas.add(mid)
            self._abiertas.remove(mid)
            self._confirmadas.discard(mid)
            self._cerradas.add(mid)
        elif tipo == 'nodo_nuevo_registrado':
            if campos['nodo'] is None or campos['nodo'] in self._nodos:
                raise ValueError('Se requiere un ID de nodo nuevo')
            self._nodos.add(campos['nodo'])
        evento = Evento(len(self.eventos) + 1, tiempo, tipo, **campos)
        self.eventos.append(evento)
        return evento

    def guardar_jsonl(self, archivo: str | Path) -> Path:
        """Guarda un snapshot atómico del registro; nunca inventa eventos."""
        from dataclasses import asdict
        destino = Path(archivo)
        destino.parent.mkdir(parents=True, exist_ok=True)
        temp = None
        try:
            with tempfile.NamedTemporaryFile('w', encoding='utf-8', newline='\n',
                                             dir=destino.parent, delete=False) as f:
                temp = f.name
                for evento in self.eventos:
                    f.write(json.dumps(asdict(evento), ensure_ascii=False, allow_nan=False) + '\n')
            os.replace(temp, destino)
        finally:
            if temp and os.path.exists(temp):
                os.unlink(temp)
        return destino

    def guardar_csv(self, archivo: str | Path) -> Path:
        from dataclasses import asdict
        destino = Path(archivo)
        destino.parent.mkdir(parents=True, exist_ok=True)
        with destino.open('w', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=CAMPOS)
            writer.writeheader()
            writer.writerows(asdict(e) for e in self.eventos)
        return destino

    def grafo_confirmado(self):
        """Nodos registrados y aristas inferidas SOLO de llegadas DFS efectivas."""
        nodos = {}
        for e in self.eventos:
            if e.tipo == 'nodo_nuevo_registrado':
                nodos[e.nodo] = (e.x, e.y)
        aristas = []
        for e in self.eventos:
            if e.tipo == 'llegada_registrada_dfs':
                # El grafo no añade nodos desconocidos a partir de un evento de llegada.
                if e.origen in nodos and e.destino in nodos:
                    aristas.append((e.origen, e.destino, e.id_maniobra))
        return nodos, aristas

    def guardar_svg(self, archivo: str | Path) -> Path:
        """Genera un diagrama topológico, NO un mapa geométrico preciso."""
        nodos, aristas = self.grafo_confirmado()
        etiquetas = list(nodos)
        ancho, alto, cx, cy, radio = 760, 540, 380, 250, 175
        posiciones = {}
        for i, etiqueta in enumerate(etiquetas):
            a = (2 * math.pi * i / max(1, len(etiquetas))) - math.pi / 2
            posiciones[etiqueta] = (cx + radio * math.cos(a), cy + radio * math.sin(a))
        partes = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {ancho} {alto}">',
                  '<rect width="100%" height="100%" fill="#101820"/>',
                  '<text x="28" y="38" fill="#ffffff" font-size="22" font-family="sans-serif">DFS — conexiones confirmadas</text>',
                  '<text x="28" y="63" fill="#b8c7d4" font-size="12" font-family="sans-serif">Diagrama topológico ilustrativo; no representa distancias reales.</text>']
        for orig, dest, _ in aristas:
            x1,y1 = posiciones[orig]; x2,y2 = posiciones[dest]
            partes.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="#58d5ac" stroke-width="4"/>')
        for etiqueta,(x,y) in posiciones.items():
            partes.extend([f'<circle cx="{x:.1f}" cy="{y:.1f}" r="24" fill="#2874a6" stroke="#a5dbfa" stroke-width="2"/>',
                           f'<text x="{x:.1f}" y="{y+5:.1f}" font-size="12" text-anchor="middle" fill="white" font-family="sans-serif">{escape(etiqueta)}</text>'])
        if not nodos:
            partes.append('<text x="380" y="260" fill="#dddddd" text-anchor="middle" font-family="sans-serif">Sin nodos registrados</text>')
        partes.append(f'<text x="28" y="505" fill="#b8c7d4" font-size="13" font-family="sans-serif">Nodos: {len(nodos)} | recorridos confirmados: {len(aristas)}</text>')
        partes.append('</svg>')
        destino = Path(archivo)
        destino.parent.mkdir(parents=True, exist_ok=True)
        destino.write_text('\n'.join(partes), encoding='utf-8')
        return destino
