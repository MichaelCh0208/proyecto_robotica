
### Obtener 5 mediciones con el Lidar

### Primera Terminal

**Paso 1.** Cargar ROS 2 Jazzy  y workspace del TurtleBot3:

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
```

**Paso 2.** Seleccionar el modelo Burger:

```bash
export TURTLEBOT3_MODEL=burger
```

**Paso 3.** Configurar la interfaz gráfica:

```bash
export QT_QPA_PLATFORM=xcb
```

**Paso 4.** Localizar los modelos necesarios:

```bash
MODELOS="$(ros2 pkg prefix turtlebot3_gazebo)/share/turtlebot3_gazebo/models"

export GZ_SIM_RESOURCE_PATH="$MODELOS${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
```

**Paso 5.** Configurar la ruta de recursos de Gazebo:

```bash
gz sim -r ~/pruebas_turtlebot3/pasillo_prueba.sdf
```


### **Segunda terminal: conectar el LiDAR con ROS 2**

**Paso 1.** Iniciar el puente del LiDAR:

```bash
ros2 run ros_gz_bridge parameter_bridge '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
```

Verificar en otro terminal

**Paso 1.** Comprobar que existe `/scan`:

```bash
ros2 topic list | grep scan
```

**Paso 2.** Verificar la frecuencia:

```bash
ros2 topic hz /scan
```

Se cancela con `Ctrl+C`

### **Tercera terminal: verificar el sensor**

**Paso 1. Verificar los tópicos de Gazebo**

```bash
gz topic -l | grep -E 'cmd_vel|odom'
```

**Paso 2. Activar el puente de movimiento y odometría**

```bash
ros2 run ros_gz_bridge parameter_bridge \
  '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' \
  '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry'

```

En otra rerminal 

**Paso 3. Confirma odometria**

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash

ros2 topic echo /odom --once
```


### Experimentos

 **Paso 3: Realizar mediciones**

``` python

python3 - <<'PY'

import math
import statistics
import rclpy
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data

rclpy.init()
nodo = rclpy.create_node("prueba_angulo_negativo")
mediciones = []

def recibir(msg):
    if len(mediciones) >= 5:
        return

    def distancia(grados):
        angulo = math.radians(grados)
        indice = round(
            (angulo - msg.angle_min) / msg.angle_increment
        )
        return msg.ranges[indice]

    mediciones.append((
        distancia(60),
        distancia(120)
    ))

suscripcion = nodo.create_subscription(
    LaserScan,
    "/scan",
    recibir,
    qos_profile_sensor_data
)

while len(mediciones) < 5:
    rclpy.spin_once(nodo, timeout_sec=1.0)

print("\nMediciones del LiDAR (metros)")
print("N°     60°       120°")

for i, (r60, r120) in enumerate(mediciones, 1):
    print(f"{i}      {r60:.4f}    {r120:.4f}")

print("\nEstadísticas")

for j, angulo in enumerate([60, 120]):
    valores = [
        fila[j] for fila in mediciones
        if math.isfinite(fila[j])
    ]

    if valores:
        print(
            f"{angulo}°: "
            f"media={statistics.mean(valores):.4f} m, "
            f"desv={statistics.pstdev(valores):.4f} m"
        )
    else:
        print(f"{angulo}°: sin mediciones válidas")

nodo.destroy_node()
rclpy.shutdown()
PY

```





**Ejecutar prueba de Frenado**

```python

python3 - <<'PY'
import time
import math
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

VELOCIDAD = 0.05
DURACION = 3.0
UMBRAL = 0.005

rclpy.init()
nodo = rclpy.create_node("prueba_frenado")

ultimo = None

def recibir_odom(msg):
    global ultimo
    ultimo = msg

nodo.create_subscription(
    Odometry, "/odom", recibir_odom, 10
)

publicador = nodo.create_publisher(Twist, "/cmd_vel", 10)

def enviar_velocidad(v):
    msg = Twist()
    msg.linear.x = v
    publicador.publish(msg)

def tiempo_odom(msg):
    t = msg.header.stamp
    return t.sec + t.nanosec * 1e-9

def posicion(msg):
    p = msg.pose.pose.position
    return p.x, p.y

try:
    print("Esperando odometria...")

    limite = time.monotonic() + 5

    while ultimo is None and time.monotonic() < limite:
        rclpy.spin_once(nodo, timeout_sec=0.1)

    if ultimo is None:
        raise RuntimeError("No se reciben datos de /odom")

    print("Iniciando avance a 0.05 m/s")

    inicio = time.monotonic()

    while time.monotonic() - inicio < DURACION:
        enviar_velocidad(VELOCIDAD)
        rclpy.spin_once(nodo, timeout_sec=0.05)

    t0 = tiempo_odom(ultimo)
    x0, y0 = posicion(ultimo)
    v0 = ultimo.twist.twist.linear.x

    print("Enviando orden de detencion...")
    enviar_velocidad(0.0)

    detenido = False
    consecutivas = 0
    ultima_muestra = t0
    limite = time.monotonic() + 3

    while time.monotonic() < limite:
        enviar_velocidad(0.0)
        rclpy.spin_once(nodo, timeout_sec=0.05)

        t = tiempo_odom(ultimo)

        if t <= ultima_muestra:
            continue

        ultima_muestra = t
        velocidad = abs(ultimo.twist.twist.linear.x)

        if velocidad < UMBRAL:
            consecutivas += 1
        else:
            consecutivas = 0

        if consecutivas >= 3:
            detenido = True
            break

    if detenido:
        x1, y1 = posicion(ultimo)

        tiempo_frenado = ultima_muestra - t0
        distancia = math.hypot(x1-x0, y1-y0)

        print("\nRESULTADOS")
        print(f"Velocidad antes de detener: {v0:.4f} m/s")
        print(f"Tiempo estimado hasta detenerse: {tiempo_frenado:.4f} s")
        print(f"Desplazamiento posterior a la orden: {distancia:.5f} m")
        print(f"Distancia en centimetros: {distancia*100:.3f} cm")
    else:
        print("No se confirmo la detencion en el tiempo previsto.")

finally:
    for _ in range(10):
        enviar_velocidad(0.0)
        rclpy.spin_once(nodo, timeout_sec=0.05)

    nodo.destroy_node()
    rclpy.shutdown()
PY

```

```python

python3 - <<'PY'
import time
import math
import statistics
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data

V = 0.05
DISTANCIA_PARADA = 0.80
UMBRAL_V = 0.005

rclpy.init()
nodo = rclpy.create_node("frenado_frente_pared")
pub = nodo.create_publisher(Twist, "/cmd_vel", 10)

estado = {
    "scan": None,
    "odom": None,
    "t0": None,
    "muestras": []
}

def odom_cb(msg):
    t = time.monotonic()
    estado["odom"] = (t, msg)

    if estado["t0"] is not None:
        p = msg.pose.pose.position
        v = msg.twist.twist.linear.x
        estado["muestras"].append((t, p.x, p.y, v))

def scan_cb(msg):
    valores = []
    n = len(msg.ranges)

    # Cinco rayos próximos a la dirección frontal.
    for i in [-2, -1, 0, 1, 2]:
        r = msg.ranges[i % n]
        if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
            valores.append(r)

    if valores:
        estado["scan"] = (
            time.monotonic(),
            statistics.median(valores)
        )

nodo.create_subscription(Odometry, "/odom", odom_cb, 10)
nodo.create_subscription(
    LaserScan, "/scan", scan_cb, qos_profile_sensor_data
)

def enviar(v):
    cmd = Twist()
    cmd.linear.x = v
    pub.publish(cmd)

def actualizar():
    rclpy.spin_once(nodo, timeout_sec=0.02)

try:
    print("Esperando /scan y /odom...")
    limite = time.monotonic() + 6

    while time.monotonic() < limite:
        actualizar()
        if estado["scan"] and estado["odom"]:
            break

    if not estado["scan"] or not estado["odom"]:
        raise RuntimeError("Faltan datos de /scan o /odom")

    d_inicial = estado["scan"][1]
    print(f"Distancia frontal inicial: {d_inicial:.4f} m")

    if d_inicial <= DISTANCIA_PARADA + 0.10:
        raise RuntimeError(
            "Coloca el robot más lejos de la pared antes de iniciar."
        )

    print("Iniciando avance a 0.05 m/s")
    inicio = time.monotonic()

    while True:
        actualizar()
        ahora = time.monotonic()

        if ahora - inicio > 60:
            raise RuntimeError("Tiempo máximo de avance alcanzado")

        if (ahora - estado["scan"][0] > 0.7 or
            ahora - estado["odom"][0] > 0.7):
            raise RuntimeError("Mediciones desactualizadas")

        distancia = estado["scan"][1]

        if distancia <= DISTANCIA_PARADA:
            break

        enviar(V)

    # Referencia inmediatamente anterior a ordenar la parada
    odom_previa = estado["odom"][1]
    p0 = odom_previa.pose.pose.position
    v0 = odom_previa.twist.twist.linear.x
    d0 = estado["scan"][1]

    estado["t0"] = time.monotonic()
    enviar(0.0)

    print("\nOrden de parada enviada")
    print(f"Distancia frontal: {d0:.4f} m")
    print(f"Velocidad previa: {v0:.4f} m/s")

    # Observar respuesta y mantener la orden de parada
    inicio_obs = time.monotonic()
    while time.monotonic() - inicio_obs < 3.0:
        actualizar()
        enviar(0.0)

    muestras = estado["muestras"]

    # Primera disminución apreciable de velocidad
    reaccion = next(
        (m for m in muestras
         if abs(m[3]) < abs(v0) - 0.005),
        None
    )

    # Primera muestra con velocidad suficientemente baja
    detenido = next(
        (m for m in muestras if abs(m[3]) < UMBRAL_V),
        None
    )

    print("\nVELOCIDAD DESPUÉS DE LA ORDEN")
    print("Tiempo (s) | Velocidad (m/s)")

    for t, x, y, v in muestras[:25]:
        print(f"{t-estado['t0']:8.4f}   | {v:8.5f}")

    if reaccion:
        print(
            f"\nPrimera reducción observada: "
            f"{reaccion[0]-estado['t0']:.4f} s"
        )

    if detenido:
        t, x1, y1, vf = detenido
        distancia = math.hypot(x1-p0.x, y1-p0.y)

        print("\nRESULTADOS")
        print(f"Tiempo hasta velocidad < {UMBRAL_V}: "
              f"{t-estado['t0']:.4f} s")
        print(f"Desplazamiento: {distancia:.6f} m")
        print(f"Desplazamiento: {distancia*100:.4f} cm")
        print(f"Velocidad final observada: {vf:.5f} m/s")
    else:
        print("No se detectó velocidad inferior al umbral.")

    if estado["scan"]:
        print(
            f"Distancia frontal final: "
            f"{estado['scan'][1]:.4f} m"
        )

finally:
    for _ in range(15):
        enviar(0.0)
        actualizar()

    nodo.destroy_node()
    rclpy.shutdown()
PY

```

---

### **Iniciando experimeto de pasillos**

### Termial 1:**Iniciar Gazebo**

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash

export TURTLEBOT3_MODEL=burger
export QT_QPA_PLATFORM=xcb

MODELOS="$(ros2 pkg prefix turtlebot3_gazebo)/share/turtlebot3_gazebo/models"
export GZ_SIM_RESOURCE_PATH="$MODELOS${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

gz sim -r ~/pruebas_turtlebot3/pasillo_prueba.sdf
```

### Terminal 2: **Puente del LiDAR**

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash

ros2 run ros_gz_bridge parameter_bridge \
  '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
```

### Terminal 3: **Puente de movimiento y odometría**

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash

ros2 run ros_gz_bridge parameter_bridge \
  '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' \
  '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry'
```

### **Terminal 4 — Ejecutar** `control_pasillo.py`

Colocar antes:

$$X=1.0,\qquad Y=0,\qquad Yaw=0 $$

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash

cd ~/Documentos/GitHub/Personal/proyecto_robotica

python3 navegacion_autonoma/control_pasillo.py
```

---
### Iniciar Gazebo en un mundo vacio

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash

export TURTLEBOT3_MODEL=burger
export QT_QPA_PLATFORM=xcb

ros2 launch turtlebot3_gazebo empty_world.launch.py
```

### Cargar el robot dentro de Gazebo

```bash
ros2 run ros_gz_sim create \
  -world interseccion_t \
  -file "$(ros2 pkg prefix turtlebot3_gazebo)/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf" \
  -name burger \
  -x 0.0 \
  -y 0.0 \
  -z 0.01 \
  -Y 0.0
```

