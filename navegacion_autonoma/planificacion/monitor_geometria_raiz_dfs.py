#!/usr/bin/env python3
"""Captura PASIVA de eventos del controlador de aproximación, paso 9.

Ejecutar antes del controlador. No publica /cmd_vel y no registra nodos DFS.
"""
import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from evidencia_raiz_dfs import validar_eventos


class MonitorGeometriaRaiz(Node):
    def __init__(self, id_maniobra: str):
        super().__init__('monitor_geometria_raiz_dfs')
        self.id_maniobra = id_maniobra
        self.eventos = []
        self.terminado = False
        self.error = None
        self.create_subscription(String, '/dfs/maniobra_estado', self.recibir, 10)

    def recibir(self, msg: String):
        try:
            e = json.loads(msg.data)
            if not isinstance(e, dict) or e.get('id_maniobra') != self.id_maniobra:
                return
            # No filtrar eventos por estado: la secuencia completa se valida al final.
            if self.terminado:
                return
            self.eventos.append(e)
            self.get_logger().info(f'Capturado {e.get("evento")} / {e.get("estado_controlador")}')
            if e.get('evento') in ('completada', 'fallida'):
                self.terminado = True
        except (ValueError, TypeError) as exc:
            self.error = str(exc)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--id-maniobra', required=True)
    p.add_argument('--salida', required=True)
    p.add_argument('--max-segundos', type=float, default=180)
    a = p.parse_args()
    if not math.isfinite(a.max_segundos) or a.max_segundos <= 0:
        p.error('Tiempo máximo inválido')
    ruta = Path(a.salida)
    if ruta.exists():
        p.error('La salida ya existe; use otro nombre para no sobrescribir evidencia')
    rclpy.init()
    node = MonitorGeometriaRaiz(a.id_maniobra)
    inicio = time.monotonic()
    try:
        node.get_logger().info('Monitor PASIVO de geometría: iniciar ANTES de --mover')
        while rclpy.ok() and not node.terminado and not node.error:
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() - inicio >= a.max_segundos:
                break
    except KeyboardInterrupt:
        node.error = 'Interrupción externa'
    finally:
        resultado = {'id_maniobra': a.id_maniobra, 'eventos': node.eventos,
                     'estado_captura': 'incompleto', 'motivo': ''}
        if node.error:
            resultado['motivo'] = node.error
        elif not node.terminado:
            resultado['motivo'] = 'Tiempo excedido sin evento terminal'
        else:
            try:
                validar_eventos(node.eventos, a.id_maniobra)
                resultado['estado_captura'] = 'geometria_fase4_confirmada'
                resultado['motivo'] = ('Transición APROXIMAR válida: fase 4 confirmó '
                                       'bordes y continuidad frontal; falta reposo independiente')
            except ValueError as exc:
                resultado['motivo'] = str(exc)
        ruta.parent.mkdir(parents=True, exist_ok=True)
        with ruta.open('x', encoding='utf-8') as f:
            json.dump(resultado, f, ensure_ascii=False, indent=2)
            f.write('\n')
        print('EVIDENCIA DE GEOMETRÍA:', ruta)
        print(json.dumps({'estado_captura': resultado['estado_captura'],
                          'motivo': resultado['motivo'],
                          'eventos': len(node.eventos)}, ensure_ascii=False, indent=2))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
