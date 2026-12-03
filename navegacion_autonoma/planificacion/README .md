# Exploración autónoma de laberintos mediante DFS

Implementación experimental de un explorador autónomo para el TurtleBot3 Burger en Gazebo Harmonic y ROS 2 Jazzy. El robot parte del exterior del laberinto, identifica las aperturas mediante LiDAR, construye incrementalmente un grafo de celdas mediante odometría y aplica búsqueda en profundidad (DFS) hasta detectar la salida o agotar las alternativas de exploración.

[![Demostración de la exploración autónoma mediante DFS](https://img.youtube.com/vi/kJRhNs-icis/0.jpg)](https://youtu.be/kJRhNs-icis)
## 1. Objetivo y alcance

El explorador no recibe la matriz binaria, el archivo SDF, las dimensiones globales ni las coordenadas de la salida. Conoce únicamente la geometría constructiva regular de los mundos generados por el integrador. Por tanto, se trata de una exploración sin mapa previo, especializada en dichos laberintos.

Esta versión mínima funcional (MVP) reutiliza el planificador topológico y parte de la lógica de seguimiento desarrollada anteriormente. Es independiente del ejecutor transaccional DFS consolidado; no sustituye los controladores de las fases 1 a 5.

## 2. Componentes reutilizados

| Componente | Responsabilidad |
| --- | --- |
| `explorador_dfs_mvp.py` | Coordinar percepción, movimiento y decisiones DFS mediante una máquina de estados. |
| `dfs_topologico.py` | Registrar nodos, administrar la pila y seleccionar exploración o retroceso. |
| `seguimiento_pasillo_core.py` | Reutilizar la ley de control y las velocidades de seguimiento. |
| `estimador_paredes_n0_dfs.py` | Estimar errores de posición y orientación respecto a las paredes. |
| `tests/test_explorador_dfs_mvp.py` | Comprobar recorridos y condiciones de fallo con sensores sintéticos. |

Los archivos se encuentran en `navegacion_autonoma/planificacion/` desde la raíz del repositorio.

## 3. Modelo geométrico

El integrador utiliza pasillos de ancho $a=0.80$ m y paredes de grosor $e=0.20$ m. La separación entre centros consecutivos es:

$$p=a+e=1.00\ \mathrm{m}.$$

El robot comienza a 0.50 m del borde exterior; el primer centro se encuentra a una distancia nominal de 1.10 m de esa pose inicial. Si $(x_0,y_0,\psi_0)$ representa la pose odométrica inicial, el centro de la celda relativa $(i,j)$ se calcula mediante:

$$
\begin{aligned}
x_{ij}&=x_0+(1.10+ip)\cos\psi_0-jp\sin\psi_0,\\
y_{ij}&=y_0+(1.10+ip)\sin\psi_0+jp\cos\psi_0.
\end{aligned}
$$

Las direcciones topológicas 0, 1, 2 y 3 corresponden respectivamente a los desplazamientos $(1,0)$, $(0,1)$, $(-1,0)$ y $(0,-1)$ en el marco relativo inicial. La identificación de celdas combina esta retícula con la odometría y las aperturas observadas.

## 4. Funcionamiento del explorador

```mermaid
flowchart TD
    A[Inicio: sensores y reposo] --> B[Ingreso al primer centro]
    B --> C[Detenerse y observar aperturas]
    C --> D{Exterior detectado?}
    D -->|Sí| E[Parada y verificación de reposo]
    D -->|No| F[Registrar llegada en DFS]
    F --> G{Alternativas disponibles?}
    G -->|Explorar o retroceder| H[Girar y avanzar a la celda destino]
    H --> C
    G -->|DFS agotado| I[Parada]
```

### 4.1. Percepción y centrado

El LiDAR permite estimar las distancias en las cuatro direcciones de la retícula. Para clasificar aperturas se emplea la mediana de las lecturas de sectores angulares de ±3°. Una distancia igual o superior a 0.78 m se considera apertura; lecturas ambiguas entre 0.56 y 0.78 m impiden confirmar la clasificación. Se requieren cinco barridos distintos con una clasificación coincidente antes de decidir.

El desplazamiento hacia el centro siguiente utiliza la pose odométrica y la corrección geométrica de paredes cuando está disponible. En zonas sin referencias bilaterales válidas se utiliza una corrección acotada respecto al rumbo y al destino odométrico.

### 4.2. Decisión DFS y retroceso

Cada celda registrada almacena sus aperturas, direcciones utilizadas y nodo padre. El planificador selecciona una apertura disponible y actualiza la pila conforme se confirman las llegadas. Si no quedan alternativas, el planificador puede ordenar un retroceso hacia un nodo anterior. El orden normal e inverso cambian la prioridad de selección de aperturas, no el mapa ni el algoritmo.

### 4.3. Detección de la salida

El reconocimiento del exterior exige una región frontal amplia y abierta junto con referencias de ambos hombros del portal. La clasificación se realiza al alcanzar el destino odométrico candidato y debe persistir durante cinco barridos. Un entorno completamente vacío no se acepta como portal de salida.

Al detectar el exterior, se solicitan velocidades nulas y se comprueba el reposo mediante cinco muestras odométricas nuevas. El registro diferencia la detección de salida de la confirmación efectiva de parada.

## 5. Estados y parámetros de control

| Estado | Función |
| --- | --- |
| `INICIO` | Verificar la pose inicial, el portal de entrada y el reposo. |
| `AVANZAR` | Desplazarse hacia el centro objetivo. |
| `CENTRO` | Verificar reposo, posición y clasificación geométrica; decidir mediante DFS. |
| `GIRAR` | Orientarse hacia la dirección seleccionada. |
| `REPOSO_GIRO` | Confirmar reposo antes de avanzar. |
| `SALIDA` | Exterior detectado. |
| `AGOTADO` | Alternativas DFS agotadas. |
| `FALLO` | Interrumpir la exploración por una condición incompatible. |

| Parámetro | Valor |
| --- | ---: |
| Velocidad lineal convencional | 0.030 m/s |
| Velocidad lineal de precaución | 0.015 m/s |
| Velocidad angular máxima durante giro | 0.30 rad/s |
| Periodo nominal de control | 0.05 s |
| Límite de frescura de sensores | 0.70 s |
| Tiempo máximo por estado activo (salvo inicio) | 125 s |
| Despeje mínimo respecto a retornos válidos | 0.20 m |

El nodo es pasivo por defecto y verifica el número de publicadores y suscriptores de `/cmd_vel` antes y durante el movimiento. Ante pérdida de sensores, deriva incompatible, obstáculo, pérdida de autoridad o excepción, solicita velocidad cero. Estas comprobaciones son experimentales y no constituyen una certificación de seguridad.

## 6. Ejecución en Gazebo

Ejecutar los comandos desde la raíz del repositorio. Mantener un único mundo abierto y ningún otro controlador de movimiento activo.

### Terminal 1 — Mundo de simulación

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger
export QT_QPA_PLATFORM=xcb
MODELOS="$(ros2 pkg prefix turtlebot3_gazebo)/share/turtlebot3_gazebo/models"
export GZ_SIM_RESOURCE_PATH="$MODELOS${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

gz sim -r Integracion_Laberinto_Gazebo/mundos/primer_laberinto.sdf
```

### Terminal 2 — Puente ROS

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
ros2 run ros_gz_bridge parameter_bridge \
  '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' \
  '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
  '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
  '/cmd_vel@geometry_msgs/msg/TwistStamped]gz.msgs.Twist'
```

### Terminal 3 — Diagnóstico y exploración

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
ros2 topic info /cmd_vel --verbose
```

Antes de iniciar el explorador deben existir cero publicadores ROS de velocidad y un suscriptor correspondiente al puente.

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -B \
  navegacion_autonoma/planificacion/explorador_dfs_mvp.py \
  --duracion 10 --registro /tmp/dfs_pasivo.json
```

Si el diagnóstico es satisfactorio y el robot permanece en la pose inicial:

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -B \
  navegacion_autonoma/planificacion/explorador_dfs_mvp.py \
  --mover --duracion 900 --registro /tmp/dfs_mvp.json
```

Para probar otra prioridad de exploración, reiniciar el mundo y ejecutar:

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -B \
  navegacion_autonoma/planificacion/explorador_dfs_mvp.py \
  --mover --orden inverso --duracion 1200 \
  --registro /tmp/dfs_mvp_retrocesos.json
```

Ante cualquier comportamiento anómalo, pausar Gazebo. No reiniciar la exploración desde una posición intermedia.

## 7. Resultados experimentales

La primera ejecución física simulada en el laberinto 5 × 5 finalizó con el estado `SALIDA`, el motivo `exterior_detectado_por_lidar` y `parada_confirmada: true`.

| Indicador | Resultado |
| --- | ---: |
| Tiempo entre inicio y detección de salida | 278.18 s (4 min 38 s) |
| Nodos registrados | 5 |
| Aristas registradas | 4 |
| Llegadas registradas | 5 |
| Retrocesos | 0 |
| Reposo final | Confirmado |

La trayectoria topológica registrada fue:

```mermaid
flowchart LR
    E[Entrada] --> A[0,0] --> B[1,0] --> C[1,1] --> D[1,2] --> F[2,2] --> S[Exterior 3,2]
```

El exterior se representa como destino final, no como un sexto nodo registrado. La pila conserva los cinco nodos de la ruta; el ensayo termina al encontrar la salida, sin exigir visitar todas las celdas del laberinto.

El tiempo indicado se obtiene de las marcas temporales de los mensajes `INICIO` y `SALIDA`; no incluye el tiempo posterior de confirmación del reposo. El registro se guarda en JSON e incluye nodos, aristas, pila, decisiones, llegadas, retrocesos, pose odométrica y estado de parada. Para conservar la evidencia:

```bash
mkdir -p navegacion_autonoma/planificacion/resultados_mvp
cp /tmp/dfs_mvp.json navegacion_autonoma/planificacion/resultados_mvp/exploracion_5x5.json
```

## 8. Pruebas offline

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -B \
  navegacion_autonoma/planificacion/tests/test_explorador_dfs_mvp.py
```

En el desarrollo inicial se reportaron cuatro pruebas exitosas utilizando rayos ideales y un modelo cinemático. El banco de pruebas utiliza la geometría del SDF para simular sensores, pero el explorador no consulta dicho archivo.

| Prueba | Resultado offline |
| --- | --- |
| Orden normal | Salida, 5 nodos, 0 retrocesos, 277.3 s. |
| Orden inverso | Salida, 9 nodos, 4 retrocesos, 683.4 s. |
| LiDAR inválido | Rechazo y parada. |
| Entorno vacío | Rechazo como entrada. |

Los resultados offline no equivalen a pruebas físicas en Gazebo. En particular, el ensayo con retrocesos todavía no cuenta con evidencia experimental aportada en esta documentación.

## 9. Limitaciones y trabajo futuro

- La navegación depende de una retícula métrica regular y de la precisión odométrica; no está diseñada para laberintos arbitrarios.
- El reconocimiento de nodos y de salida es experimental y puede verse afectado por ruido, deriva o geometrías ambiguas.
- Se ha confirmado un recorrido hasta la salida en Gazebo para un laberinto 5 × 5; falta validar otros mundos y el retroceso físico del MVP.
- La visualización del laberinto 15 × 15 no constituye validación de su exploración autónoma.
- El MVP no incorpora toda la infraestructura de reservas y validación transaccional del ejecutor DFS definitivo ni todos los controladores independientes de las fases anteriores.
- Se conserva la velocidad convencional; el perfil de 0.060 m/s permanece aplazado.

El resultado obtenido constituye una demostración funcional de exploración incremental sin mapa previo en el escenario probado, no una garantía de resolución de cualquier laberinto.
