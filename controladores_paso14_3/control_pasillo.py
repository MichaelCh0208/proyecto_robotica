#!/usr/bin/env python3
"""
FASE 1  Control autonomo de un pasillo recto (ROS 2 Jazzy + Gazebo Harmonic).

Objetivo:
    Avanzar a velocidad nominal, corregir posicion lateral y orientacion,
    y detenerse antes de la pared frontal, sin implementar todavia giros ni DFS.

Hipotesis del primer experimento:

    - Pasillo RECTO de anchura libre fija M=0.80 m, con pared al final.
    - El LiDAR mira hacia +X del robot; 90 grados es izquierda y 270 grados derecha.
    - Los rayos 60 grados y 120 grados alcanzan la MISMA pared lateral izquierda.
    - No hay otros programas publicando velocidades simultaneamente.

ECUACIONES DEDUCIDAS EN NUESTRO ANALISIS:
    (1) e_y = (d_izquierda - d_derecha)/2
    (2) P_i = (r_i cos(theta_i), r_i sin(theta_i))
    (3) alpha = atan2(y_2 - y_1, x_2 - x_1)  [recta modulo 180 grados]
    (4) e_theta = -alpha
    (5) omega = saturar(k_y e_y - k_theta e_theta, ±omega_max)
    (6) dot(e_y) = -v sin(e_theta)
    (7) d_centro = d_lidar_frontal + offset_x_del_lidar
    (8) d_umbral_lidar = M/2 - offset_x_del_lidar + margen_frontal

NOTA: este codigo es una PRIMERA PRUEBA, no un sistema de seguridad certificado.
"""

import math                            # Funciones trigonometricas para las ecuaciones (2)-(4).
import statistics                      # Mediana para disminuir lecturas anomalas.
import time                            # Reloj monotonico para comprobar que /scan no quede congelado.
from collections import deque          # Ventana deslizante de cinco barridos.

import rclpy                           # Cliente de ROS 2 para Python.
from rclpy.node import Node            # Clase base de un nodo de ROS 2.
from rclpy.qos import qos_profile_sensor_data  # QoS compatible con LaserScan.
from geometry_msgs.msg import Twist    # Mensaje que transporta v y omega a /cmd_vel.
from nav_msgs.msg import Odometry      # Lectura de posicion y velocidad mediante /odom.
from sensor_msgs.msg import LaserScan  # Lecturas del LiDAR mediante /scan.


################################## 1. PARAMETROS EXPERIMENTALES ################################

M = 0.80                             # [m] Ancho libre de nuestro pasillo de prueba.
V_NOMINAL = 0.05                     # [m/s] Velocidad de avance que seleccionamos.
V_PRECAUCION = 0.025                 # [m/s] Avance reducido si hay poco margen lateral.
K_Y = 2.0                            # [(rad/s)/m] Intensidad de correccion lateral; a ajustar.
K_THETA = 1.0                        # [1/s] Intensidad de correccion angular; a ajustar.
OMEGA_MAX = 0.30                     # [rad/s] Limite absoluto de velocidad angular.
ANGULO_OBJETIVO_MAX = math.radians(10.0)  # Máxima orientación deseada: ±10°

N_MEDIANA = 5                       # [barridos] Ventana temporal acordada en el analisis.
INICIO_LATERAL = 0.015               # [m] Activar correccion desde 1.5 cm de desviacion.
FIN_LATERAL = 0.005                  # [m] Finalizar correccion por debajo de 0.5 cm.
INICIO_ANGULAR = math.radians(2.0)  # [rad] Activar correccion desde 2 grados de error.
FIN_ANGULAR = math.radians(0.5)      # [rad] Finalizar correccion por debajo de 0.5 grados.

# En nuestro Gazebo, d_scan = d_centro + 0.035 m cuando Yaw=0(en gazebo se hace aproximaciones
# no se cumple como tal la igualdad, es un valor aproximado).
# Por eso el desplazamiento frontal estimado del LiDAR es aproximadamente -0.035 m.
# Es una CALIBRACION PROVISIONAL deducida de nuestras mediciones; verificar al cambiar modelo.

OFFSET_LIDAR_X = -0.035              # [m] Posicion del LiDAR respecto al centro, eje +X.
DIST_CENTRO_OBJETIVO = M / 2.0      # [m] Ecuacion: parar cerca de M/2 = 0.40 m.
MARGEN_FRONTAL = 0.060               # [m] Reserva inicial frente a errores y retardo.

# Ecuacion (7): si el sensor esto detras del centro, mide MAS que d_centro.
# Ecuacion (8): ordenaremos parar ANTES del objetivo geometrico, por seguridad.

# [m] Con estos valores: 0.495 m desde el LiDAR.
UMBRAL_FRONTAL_LIDAR = (
    DIST_CENTRO_OBJETIVO - OFFSET_LIDAR_X + MARGEN_FRONTAL
)

# [m] Detencion inmediata si se cruza esta barrera.                                     
UMBRAL_FRONTAL_EMERGENCIA = (
    DIST_CENTRO_OBJETIVO - OFFSET_LIDAR_X + 0.015
)                                     

# El radio se usa solo como APROXIMACION CONSERVADORA de la envolvente del robot.
RADIO_ENVOLVENTE = 0.15              # [m] Revisar frente a la geometria real del modelo.
MARGEN_LATERAL = 0.05                # [m] Separacion adicional respecto a paredes.
DIST_LATERAL_MIN = RADIO_ENVOLVENTE + MARGEN_LATERAL  # [m] Limite de emergencia.
DIST_LATERAL_PRECAUCION = 0.27       # [m] Bajo este valor reducir la velocidad lineal.
ANGULO_MAX_SEGURIDAD = math.radians(20.0)  # [rad] No avanzamos si orientacion es excesiva.

MAX_EDAD_SCAN = 0.70                 # [s] A 5 Hz, evita seguir andando con scan congelado.
MAX_EDAD_ODOM = 0.70                 # [s] Detenerse si la odometria deja de llegar.
MAX_ESPERA_INICIAL = 10.0            # [s] Plazo para reunir los cinco primeros barridos.
MAX_TIEMPO_AVANCE = 75.0             # [s] Limite adicional de la prueba frente a la pared.
PERIODO_CONTROL = 0.05               # [s] Intentar publicar /cmd_vel cada 50 ms.


def limitar(valor, minimo, maximo):
    """Saturacion de la ecuacion (5), para no exigir giros excesivos."""
    return max(minimo, min(valor, maximo))  # Respeta el intervalo [minimo, maximo].


def rayo(msg, grados):
    """Extrae el rango y el angulo REAL del rayo mas proximo a 'grados'."""
    pedido = math.radians(grados % 360)     # Convertir grados a radianes.
    indice = round((pedido - msg.angle_min) / msg.angle_increment)  # Indice de LaserScan.
    if not 0 <= indice < len(msg.ranges):  # Comprobar que el Indice pertenece al barrido.
        return None                       # Dato invalido: no usar en el control.
    distancia = float(msg.ranges[indice])  # Distancia observada, en metros.
    if not math.isfinite(distancia):       # Ignorar inf, -inf y NaN.
        return None
    if not msg.range_min <= distancia <= msg.range_max:  # Rango valido del sensor.
        return None
    angulo_real = msg.angle_min + indice * msg.angle_increment  # Angulo REAL del indice.
    return distancia, angulo_real         # Se necesitan ambos para ecuacion (2).


def mediana_sector(msg, angulos):
    """Filtrado espacial: mediana de rayos vecinos dentro de UN barrido."""
    distancias = []                       # Acumular los rangos validos.
    for grados in angulos:                # Examinar rayos de un sector pequeno.
        lectura = rayo(msg, grados)       # Extraer un rango con controles de validez.
        if lectura is not None:           # Descartar solamente las lecturas invalidas.
            distancias.append(lectura[0]) # Guardar distancia en metros.
    if len(distancias) < 3:               # Necesitamos al menos tres de cinco rayos.
        return None                      # Fallar de forma segura si faltan datos.
    return statistics.median(distancias)  # Valor espacial representativo.


def estimar_errores(msg):
    """Calcula e_y y e_theta usando las ecuaciones (1)-(4)."""
    izquierda = mediana_sector(msg, [88, 89, 90, 91, 92])    # Pared izquierda.
    derecha = mediana_sector(msg, [268, 269, 270, 271, 272])  # Pared derecha.
    frontal = mediana_sector(msg, [358, 359, 0, 1, 2])      # Pared frontal.
    r60 = rayo(msg, 60)                     # Primera muestra para orientacion.
    r120 = rayo(msg, 120)                   # Segunda muestra de la MISMA pared.
    if None in (izquierda, derecha, frontal, r60, r120):
        return None                        # No conducir sin todos los datos esenciales.

    # Ecuacion (1): error lateral POSITIVO hacia la derecha del pasillo.
    e_y = (izquierda - derecha) / 2.0       # Aproximacion para |e_theta| pequeno.

    # Ecuacion (2): convertir cada rayo polar a punto en el marco del LiDAR.
    x1 = r60[0] * math.cos(r60[1])         # Coordenada X del primer punto.
    y1 = r60[0] * math.sin(r60[1])         # Coordenada Y del primer punto.
    x2 = r120[0] * math.cos(r120[1])       # Coordenada X del segundo punto.
    y2 = r120[0] * math.sin(r120[1])       # Coordenada Y del segundo punto.

    # Ecuacion (3): inclinacion de la recta definida por P1 y P2.
    alpha = math.atan2(y2 - y1, x2 - x1)  # Angulo dirigido de P1 hacia P2.
    alpha = (alpha + math.pi / 2) % math.pi - math.pi / 2  # La recta no tiene sentido.

    # Ecuacion (4): la pared se inclina en sentido contrario al giro del robot.
    e_theta = -alpha                      # Positivo si el robot apunta a la izquierda.
    return e_y, e_theta, frontal, izquierda, derecha  # Datos de control y seguridad.


class ControlPasillo(Node):
    """Nodo Unico y editable en VS Code para esta primera fase de navegacion."""

    def __init__(self):
        super().__init__("control_pasillo")           # Registrar nodo ROS 2.
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)  # Comandos de movimiento.
        self.create_subscription(LaserScan, "/scan", self.al_recibir_scan,qos_profile_sensor_data)  # LiDAR desde el puente.
        self.create_subscription(Odometry, "/odom", self.al_recibir_odom, 10)

        self.lateral = deque(maxlen=N_MEDIANA)        # Ultimos cinco errores laterales.
        self.angular = deque(maxlen=N_MEDIANA)        # Ultimos cinco errores angulares.
        self.frontal = deque(maxlen=N_MEDIANA)        # Ultimas cinco distancias frontales.
        self.ultima_lectura = None                  # Lectura mas reciente sin mediana temporal.
        self.t_scan = None                         # Instante de recepcion del ultimo /scan.
        self.t_odom = None                         # Instante de recepcion del ultimo /odom.
        self.odom = None                           # Ultimo mensaje de odometria.
        self.corrigiendo = False                    # Estado de histeresis del controlador.
        self.finalizado = False                     # Bandera para salir del programa.
        self.motivo_final = ""                      # Explicacion del motivo de parada.
        self.t_inicio = None                       # Inicio del movimiento (no de la espera).
        self.t_log = 0.0                           # Ultima impresion de diagnostico.

    def al_recibir_scan(self, msg):
        valores = estimar_errores(msg)              # Ejecutar ecuaciones (1)-(4).
        if valores is None:                        # Si falta un rayo, no avanzar con datos viejos.
            self.ultima_lectura = None
            self.t_scan = time.monotonic()
            return
        ey, et, frente, izq, der = valores         # Desempaquetar errores y distancias.
        self.lateral.append(ey)                    # Actualizar ventana temporal lateral.
        self.angular.append(et)                    # Actualizar ventana temporal angular.
        self.frontal.append(frente)                # Actualizar ventana temporal frontal.
        self.ultima_lectura = valores              # Conservar tambien datos del barrido actual.
        self.t_scan = time.monotonic()              # Marca de llegada para supervision.

    def al_recibir_odom(self, msg):
        self.odom = msg                            # Guardar posicion actual para el informe.
        self.t_odom = time.monotonic()              # Detectar perdidas de odometria.

    def enviar(self, v, omega):
        orden = Twist()                            # Crear mensaje de velocidad.
        orden.linear.x = float(v)                  # Componente lineal hacia adelante (+X).
        orden.angular.z = float(omega)             # Giro ROS: positivo a la izquierda.
        self.pub.publish(orden)                    # Publicar el comando en /cmd_vel.

    def parar(self, motivo):
        self.enviar(0.0, 0.0)                      # Detener avance y rotacion.
        self.finalizado = True                     # No volver a ordenar avance.
        self.motivo_final = motivo                 # Conservar razon para imprimirla al final.
        self.get_logger().info(f"PARADA: {motivo}")

    def iteracion(self):
        ahora = time.monotonic()                   # Marca de tiempo para esta decision.

        # Comprobar que los sensores esten presentes y recientes ANTES de avanzar.
        if self.t_scan is None or self.t_odom is None:
            self.enviar(0.0, 0.0)                 # Esperar parado hasta tener ambos topicos.
            return
        if ahora - self.t_scan > MAX_EDAD_SCAN or ahora - self.t_odom > MAX_EDAD_ODOM:
            self.parar("Se perdieron lecturas recientes de /scan o /odom")
            return
        if self.ultima_lectura is None:            # Hubo un barrido incompleto o invalido.
            self.parar("LiDAR sin rayos esenciales validos")
            return
        if len(self.lateral) < N_MEDIANA:          # No arrancar hasta reunir cinco barridos.
            self.enviar(0.0, 0.0)
            return

        # MEDIANAS TEMPORALES: descartar la influencia de valores atipicos aislados.
        ey = statistics.median(self.lateral)      # Error lateral filtrado para ecuacion (5).
        et = statistics.median(self.angular)      # Error angular filtrado para ecuacion (5).
        f_filtrado = statistics.median(self.frontal)  # Distancia frontal mas estable.
        _, _, f_actual, izquierda, derecha = self.ultima_lectura  # Seguridad con dato actual.

        # Seguridad frontal: objetivo geometrico M/2 + reserva de distancia.
        if f_actual <= UMBRAL_FRONTAL_EMERGENCIA:
            self.parar("Barrera frontal de emergencia alcanzada")
            return
        if f_filtrado <= UMBRAL_FRONTAL_LIDAR:
            self.parar("Distancia frontal objetivo con margen alcanzada")
            return

        # Seguridad lateral: no asumir que el control proporcional siempre basta.
        if min(izquierda, derecha) <= DIST_LATERAL_MIN:
            self.parar("Separacion lateral insuficiente")
            return
        if abs(et) > ANGULO_MAX_SEGURIDAD:
            self.parar("Orientacion demasiado grande para esta prueba de pasillo")
            return

        if self.t_inicio is None:                  # Aqui comienza efectivamente la prueba.
            self.t_inicio = ahora
            self.get_logger().info("Iniciando avance automatico en pasillo recto")
        if ahora - self.t_inicio > MAX_TIEMPO_AVANCE:
            self.parar("Tiempo maximo de la prueba alcanzado")
            return

        # HISTERESIS: iniciar solo con error importante y finalizar al reducir AMBOS errores.
        if not self.corrigiendo:
            if abs(ey) > INICIO_LATERAL or abs(et) > INICIO_ANGULAR:
                self.corrigiendo = True           # Empezar a corregir.
        else:
            if abs(ey) < FIN_LATERAL and abs(et) < FIN_ANGULAR:
                self.corrigiendo = False          # Ambos errores ya son pequenos.

        
        # PASO 1: Calcular la orientacion objetivo segun el error lateral.
        theta_obj = limitar(
            (K_Y / K_THETA) * ey,
            -ANGULO_OBJETIVO_MAX,
            ANGULO_OBJETIVO_MAX
        )

        # PASO 2: Calcular el error respecto a esa orientacion objetivo.
        error_rumbo = theta_obj - et

        # PASO 3: Calcular y limitar la velocidad angular.
        omega_calculada = K_THETA * error_rumbo

        omega = limitar(
            omega_calculada,
            -OMEGA_MAX,
            OMEGA_MAX
        )

        # Evitar correcciones innecesarias cuando ambos errores son pequenos.
        if not self.corrigiendo:
            omega = 0.0
            theta_obj = 0.0

        # Velocidad constante NOMINAL; reduccion si el robot se aproxima a una pared lateral.
        v = V_NOMINAL
        if min(izquierda, derecha) < DIST_LATERAL_PRECAUCION:
            v = V_PRECAUCION                      # Da mas tiempo para corregir la orientacion.

        self.enviar(v, omega)                     # Enviar movimiento a Gazebo.

        if ahora - self.t_log >= 1.0:             # Mostrar diagnostico aproximadamente cada s.
            self.t_log = ahora
            self.get_logger().info(
            f"frente={f_filtrado:.3f} m | "
            f"ey={ey:+.3f} m | et={math.degrees(et):+.2f} grados | "
            f"theta_obj={math.degrees(theta_obj):+.2f}grados | "
            f"v={v:.3f} m/s | omega={omega:+.3f} rad/s"
            )


def main():
    rclpy.init()                                  # Iniciar comunicacion con ROS 2.
    nodo = ControlPasillo()                       # Crear nuestro controlador.
    inicio_espera = time.monotonic()              # Evitar quedar esperando sensores para siempre.
    ultimo_control = 0.0

    try:
        while rclpy.ok() and not nodo.finalizado:
            rclpy.spin_once(nodo, timeout_sec=0.02)  # Atender callbacks de scan y odom.
            ahora = time.monotonic()
            if ahora - inicio_espera > MAX_ESPERA_INICIAL and nodo.t_inicio is None:
                nodo.parar("No llegaron suficientes mediciones al iniciar")
                break
            if ahora - ultimo_control >= PERIODO_CONTROL:
                ultimo_control = ahora
                nodo.iteracion()                  # Tomar decision de control.

    except KeyboardInterrupt:
        nodo.get_logger().warn("Interrupcion manual Ctrl+C")
    finally:
        # Detenerse incluso si hay excepcion o si se interrumpe el programa.
        for _ in range(12):
            nodo.enviar(0.0, 0.0)                # Repetir cero por posibles perdidas de mensajes.
            if rclpy.ok():
                rclpy.spin_once(nodo, timeout_sec=0.05)
        if nodo.odom is not None:
            p = nodo.odom.pose.pose.position
            nodo.get_logger().info(f"Odometría final: x={p.x:.3f}, y={p.y:.3f}")
        nodo.get_logger().info(f"Resultado: {nodo.motivo_final or 'Interrumpido'}")
        nodo.destroy_node()                       # Liberar recursos de nuestro nodo.
        if rclpy.ok():
            rclpy.shutdown()                      # Cerrar ROS 2 limpiamente.


if __name__ == "__main__":
    main()                                        # Permitir ejecucion directa desde terminal.
