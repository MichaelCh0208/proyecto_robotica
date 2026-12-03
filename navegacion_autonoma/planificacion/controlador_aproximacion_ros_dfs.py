#!/usr/bin/env python3
"""Paso 7: adaptador ROS para ensayar fase 4.2 con eventos observables.

NO ejecuta DFS ni confirma nodos. Reutiliza AproximacionCruce intacto.
En --mover publica comandos mediante ese controlador, por lo que usar SOLO
con el escenario, puente y espacio libre verificados; supervisión humana.
"""
import argparse
import json
import math
import signal
import sys
import time
from pathlib import Path

import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

BASE = Path(__file__).resolve().parents[1]
CONTROL = BASE / 'control'
sys.path.insert(0, str(CONTROL))
from aproximacion_cruce_cuatro_direcciones import AproximacionCruce  # noqa: E402
from eventos_maniobra import EventoManiobra, puede_ordenar_velocidad  # noqa: E402
from sincronizacion_eventos_dfs import (  # noqa: E402
    receptores_listos, validar_reserva_antes_de_mover
)


class AproximacionConEventos(AproximacionCruce):
    def __init__(self, *, mover: bool, id_maniobra: str, max_segundos: float):
        super().__init__(mover)
        self.event_pub = self.create_publisher(String, '/dfs/maniobra_estado', 10)
        self.id_maniobra = id_maniobra
        self.max_segundos = max_segundos
        self.t_inicio = time.monotonic()
        self.ultimo_evento = None
        # No publicar 'iniciada' hasta descubrir los dos monitores.
        # No se hace spin durante la espera: super() ya creó el temporizador
        # de control, que podría generar movimiento si se despachara.
        self.sincronizado = False
        self.create_timer(0.1, self.vigilancia)

    def sincronizar_receptores(self, timeout_s: float = 8.0, interrumpido=None) -> bool:
        """Barrera previa al movimiento; no ejecuta callbacks de control.

        Exige monitores con nombres concretos. Comprobar el grafo DDS no
        garantiza entrega futura: los monitores seguirán validando secuencia.
        """
        fin = time.monotonic() + timeout_s
        while rclpy.ok(context=self.context) and time.monotonic() < fin:
            if interrumpido is not None and interrumpido():
                return False
            endpoints = self.get_subscriptions_info_by_topic('/dfs/maniobra_estado')
            if receptores_listos(endpoints):
                self.sincronizado = True
                self.t_inicio = time.monotonic()
                self.get_logger().info('DFS SINCRONIZADO: los dos monitores descubiertos; inicio autorizado')
                self.emitir('iniciada', 'Inicio del controlador de aproximación, sin confirmación DFS')
                return True
            time.sleep(0.05)
        self.get_logger().error('DFS SINCRONIZACIÓN FALLIDA: faltan monitores; NO se inicia movimiento')
        return False

    def emitir(self, evento: str, detalle: str):
        mensaje = String()
        mensaje.data = EventoManiobra(
            self.id_maniobra, evento, self.estado, time.monotonic(), detalle
        ).serializar()
        if not rclpy.ok(context=self.context):
            return False
        try:
            self.event_pub.publish(mensaje)
        except Exception:
            if not rclpy.ok(context=self.context):
                return False
            raise
        self.get_logger().info('DFS EVENTO: ' + mensaje.data)
        return True

    def set_estado(self, s, nota):
        anterior = self.estado
        super().set_estado(s, nota)
        if anterior != self.estado:
            self.emitir('estado', nota)

    def fallar(self, msg):
        if self.terminado:
            return
        if not rclpy.ok(context=self.context):
            self.terminado = True
            self.razon = 'PARADA DE SEGURIDAD: ' + msg
            return
        super().fallar(msg)
        self.emitir('fallida', self.razon)

    def terminar(self, msg):
        if self.terminado:
            return
        if not rclpy.ok(context=self.context):
            self.terminado = True
            self.razon = 'ENSAYO TERMINADO: ' + msg
            return
        super().terminar(msg)
        self.emitir('completada', self.razon)

    def vigilancia(self):
        if not self.sincronizado:
            return
        if self.terminado:
            return
        if time.monotonic() - self.t_inicio >= self.max_segundos:
            self.fallar('Tiempo máximo del ensayo excedido')
            return
        if not self.mover:
            return
        # El puente debe ser el único suscriptor de /cmd_vel en esta prueba;
        # se acepta al menos uno, pues pueden existir monitores pasivos.
        publishers = self.count_publishers('/cmd_vel')
        subscribers = self.pub.get_subscription_count() if self.pub is not None else 0
        now = time.monotonic()
        recientes = (self.scan is not None and self.odom is not None
                     and self.last_scan is not None and self.last_odom is not None
                     and now - self.last_scan <= 0.6 and now - self.last_odom <= 0.6)
        if not puede_ordenar_velocidad(
            publicadores=publishers, suscriptores=subscribers,
            lecturas_recientes=recientes, bloqueado=False
        ):
            # Hay gracia inicial mientras arranca el DDS y llegan primeros datos.
            if now - self.t_inicio > 3.0:
                self.fallar(f'Precondiciones ROS no cumplidas: publicadores={publishers}, '
                            f'suscriptores={subscribers}, sensores_recientes={recientes}')

    def publicar(self, v=0., w=0.):
        if not rclpy.ok(context=self.context):
            self.ultimo_v = 0.
            self.ultimo_w = 0.
            return
        # Rechazar comando no nulo si hay conflicto explícito, sin alterar
        # la lógica geométrica del controlador original.
        if self.mover and (abs(v) > 1e-10 or abs(w) > 1e-10):
            if self.count_publishers('/cmd_vel') != 1:
                super().publicar(0., 0.)
                self.fallar('Conflicto de autoridad /cmd_vel')
                return
            if self.pub is None or self.pub.get_subscription_count() < 1:
                super().publicar(0., 0.)
                self.fallar('No hay puente receptor de /cmd_vel')
                return
        super().publicar(v, w)


def main():
    ap = argparse.ArgumentParser(description='Adaptador de aproximación fase 4 para observación DFS')
    modos = ap.add_mutually_exclusive_group()
    modos.add_argument('--diagnostico', action='store_true', help='Predeterminado: no mueve')
    modos.add_argument('--mover', action='store_true', help='Autoriza movimiento bajo supervisión')
    ap.add_argument('--id-maniobra', default='ensayo-centro-001')
    ap.add_argument('--reserva', help='JSON de reserva DFS S->N0 que se comprueba antes de mover')
    ap.add_argument('--max-segundos', type=float, default=150.)
    ap.add_argument('--espera-monitores', type=float, default=8.0)
    args = ap.parse_args()
    if not math.isfinite(args.max_segundos) or args.max_segundos <= 0:
        ap.error('--max-segundos debe ser positivo y finito')
    if not math.isfinite(args.espera_monitores) or args.espera_monitores <= 0:
        ap.error('--espera-monitores debe ser positivo y finito')

    # Nunca depender del manejador de señales de rclpy para detener el robot:
    # podría invalidar el contexto antes de publicar v=w=0.
    solicitud = {'interrumpida': False}

    def marcar_interrupcion(_signum, _frame):
        solicitud['interrumpida'] = True

    anterior_int = signal.getsignal(signal.SIGINT)
    anterior_term = signal.getsignal(signal.SIGTERM)
    nodo = None
    inicializado = False
    try:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        inicializado = True
        signal.signal(signal.SIGINT, marcar_interrupcion)
        signal.signal(signal.SIGTERM, marcar_interrupcion)

        # Verificar plazo de reserva ANTES de iniciar maniobra, en el mismo
        # reloj monotónico que creó la reserva (misma máquina y arranque).
        if args.mover and args.reserva:
            datos = json.loads(Path(args.reserva).read_text(encoding='utf-8'))
            validar_reserva_antes_de_mover(
                datos, args.id_maniobra, time.monotonic(),
                args.max_segundos + args.espera_monitores
            )

        nodo = AproximacionConEventos(mover=args.mover,
                                     id_maniobra=args.id_maniobra,
                                     max_segundos=args.max_segundos)
        if not nodo.sincronizar_receptores(
            args.espera_monitores,
            interrumpido=lambda: solicitud['interrumpida']
        ):
            # No se ejecutó ningún callback de movimiento durante la espera.
            # No emitir un evento de maniobra no iniciada.
            if rclpy.ok(context=nodo.context):
                nodo.publicar(0., 0.)
            return 2

        while rclpy.ok(context=nodo.context) and not nodo.terminado:
            if solicitud['interrumpida']:
                nodo.fallar('Interrupción por usuario')
                break
            rclpy.spin_once(nodo, timeout_sec=0.1)
        return 0
    except KeyboardInterrupt:
        if nodo is not None and not nodo.terminado and rclpy.ok(context=nodo.context):
            nodo.fallar('Interrupción por usuario')
        return 130
    except (OSError, ValueError, json.JSONDecodeError) as exc:
        # Reserva inválida o no vigente: abortar sin ejecutar movimiento.
        print(f'INICIO DFS RECHAZADO: {exc}', file=sys.stderr)
        return 2
    finally:
        try:
            if nodo is not None:
                if rclpy.ok(context=nodo.context):
                    if not nodo.terminado and nodo.sincronizado:
                        nodo.fallar('Finalización anticipada del adaptador')
                    nodo.cerrar()
                    # Dar oportunidad a DDS para despachar el último evento.
                    time.sleep(0.15)
                else:
                    # Ya no existe un canal ROS válido para ordenar la parada.
                    # Requiere supervisión y watchdog independiente.
                    pass
        finally:
            try:
                if nodo is not None:
                    nodo.destroy_node()
            finally:
                if inicializado and rclpy.ok():
                    rclpy.shutdown()
                signal.signal(signal.SIGINT, anterior_int)
                signal.signal(signal.SIGTERM, anterior_term)


if __name__ == '__main__':
    raise SystemExit(main())
