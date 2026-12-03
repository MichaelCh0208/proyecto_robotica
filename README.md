# Exploración autónoma de laberintos mediante DFS

**Proyecto final de Robótica — Universidad Nacional de Colombia, Sede Manizales**

Este proyecto desarrolla un sistema de navegación autónoma para el robot TurtleBot3 Burger en laberintos generados proceduralmente y simulados en Gazebo. El objetivo es que el robot ingrese al laberinto, explore sus conexiones mediante búsqueda en profundidad (DFS) y se detenga al identificar la salida, utilizando mediciones LiDAR y odometría, sin recibir previamente el mapa ni las coordenadas de salida.

## 1. Arquitectura del proyecto

El desarrollo se divide en cuatro componentes:

| Componente | Función |
| --- | --- |
| Generador de laberintos | Construcción aleatoria mediante DFS, representación binaria y almacenamiento de escenarios. |
| Integrador de Gazebo | Conversión de la matriz binaria en un mundo SDF, agrupación de paredes y posicionamiento inicial del robot. |
| Navegación autónoma | Reconocimiento geométrico, seguimiento de pasillos, giros, recuperación y retorno. |
| Exploración DFS | Construcción incremental del grafo, selección de aperturas, retroceso y detección de la salida. |

El generador y el integrador conocen la geometría completa del escenario; el explorador no consulta esa información durante la navegación. La versión experimental utiliza la separación regular de 1 m entre centros de celdas, el ancho de pasillo de 0,80 m y la pose inicial establecida por el integrador.

## 2. Generación e integración del laberinto

El generador representa las paredes y espacios transitables mediante una matriz binaria. El integrador convierte esta representación en geometría física, empleando pasillos de 0,80 m, paredes de 0,20 m de grosor y 0,40 m de altura. Las celdas ocupadas se agrupan en cajas rectangulares disjuntas para reducir el número de elementos del escenario sin alterar su geometría.

- [Generador de laberintos](generador_laberinto/README.md)
- [Integrador de laberintos en Gazebo](Integracion_Laberinto_Gazebo/README.md)
- [Análisis y deducciones del integrador](Integracion_Laberinto_Gazebo/documentacion/Analisis_y_Deducciones.md)

| Tamaño de generación | Matriz binaria | Dimensiones físicas | Celdas de pared → cajas | Reducción |
| --- | --- | --- | --- | --- |
| 5 × 5 | 7 × 7 | 3,20 × 3,20 m | 30 → 7 | 76,67 % |
| 15 × 15 | 27 × 27 | 13,20 × 13,20 m | 390 → 102 | 73,85 % |

Ambos escenarios fueron generados y visualizados en Gazebo. La reducción corresponde al número de cajas, no a una medición del rendimiento del simulador.

## 3. Fases de navegación autónoma

La navegación se desarrolló progresivamente, aislando cada situación geométrica antes de abordar la exploración completa.

| Fase | Situación | Desarrollo |
| --- | --- | --- |
| 1 | Pasillo recto | Estimación de paredes, orientación, desplazamiento lateral y control de seguimiento. [Documentación](navegacion_autonoma/fases/fase_1_pasillo_recto/documentacion/Fase_1_Analisis_y_Deducciones.md) |
| 2 | Esquina en L | Aproximación, giro de 90° y recuperación del centro del nuevo pasillo. [Documentación](navegacion_autonoma/fases/fase_2_esquina_L/documentacion/Fase_2_Analisis_y_Deducciones.md) |
| 3 | Intersección en T | Detección de aperturas, estimación del centro y selección del giro. [Documentación](navegacion_autonoma/fases/fase_3_interseccion_T/documentacion/Fase_3_Analisis_y_Deducciones.md) |
| 4 | Cruce de cuatro direcciones | Reconocimiento del cruce, centrado y recuperación de referencias tras la salida. [Documentación](navegacion_autonoma/fases/fase_4_cruce_4_direcciones/documentacion/Fase_4_Analisis_y_Deducciones.md) |
| 5 | Retorno y velocidad | Giro de 180°, retorno al cruce, regulación de velocidad y comprobaciones de parada. [Documentación](navegacion_autonoma/fases/fase_5_retorno_y_velocidad/documentacion/Fase_5_Analisis_y_Deducciones.md) |

## 4. Exploración autónoma mediante DFS

El robot utiliza LiDAR para reconocer las aperturas y odometría para estimar su posición y orientación. A medida que avanza, registra nodos y aristas en un grafo topológico. DFS selecciona una dirección todavía no explorada y, cuando no quedan alternativas, retrocede hacia el nodo padre.

Se desarrollaron dos líneas complementarias de integración:

- **Ejecutor transaccional DFS:** separa la planificación, autorización, ejecución y validación independiente de las maniobras. Se comprobó experimentalmente una transición completa desde un cruce hasta un callejón terminal.
- **Explorador DFS experimental (MVP):** reutiliza el planificador, el ajuste de paredes y la ley de seguimiento mediante una máquina de estados especializada en la retícula regular del integrador. Permite ejecutar una exploración continua sin mapa previo hasta detectar la salida.

Documentación y código:

- [Arquitectura y clasificación DFS](Consolidacion_Robotica_para_DFS/Consolidacion_Robotica_DFS/documentacion/00_Clasificacion_y_Arquitectura_DFS.md)
- [Deducciones matemáticas de las fases 1 a 5](Consolidacion_Robotica_para_DFS/Consolidacion_Robotica_DFS/documentacion/01_Deducciones_Matematicas_Fases_1_a_5.md)
- [Análisis experimental, cambios y errores](Consolidacion_Robotica_para_DFS/Consolidacion_Robotica_DFS/documentacion/02_Analisis_Experimental_Cambios_y_Errores.md)
- [Validación de la primera transición DFS](navegacion_autonoma/fases/fase_5_retorno_y_velocidad/documentacion/validacion_transicion_dfs_n0_n1.md)
- [Guía del explorador MVP](Explorador_DFS_MVP/LEEME_DFS_MVP.md)
- [Código del explorador MVP](navegacion_autonoma/planificacion/explorador_dfs_mvp.py)

## 5. Resultados experimentales

### Exploración del laberinto 5 × 5

El explorador ingresó desde el exterior, registró cinco nodos, recorrió cuatro aristas internas y detectó la salida mediante LiDAR. El registro final confirmó el reposo del robot.

| Indicador | Resultado en Gazebo |
| --- | --- |
| Estado final | `SALIDA` |
| Motivo | `exterior_detectado_por_lidar` |
| Tiempo entre registros inicial y final | 278,18 s (4 min 38 s) |
| Nodos registrados / llegadas | 5 / 5 |
| Aristas internas registradas | 4 |
| Retrocesos | 0 |
| Parada confirmada | Sí |

Recorrido topológico registrado: `(0,0) → (1,0) → (1,1) → (1,2) → (2,2) → exterior`.

### Validación complementaria

| Verificación | Resultado |
| --- | --- |
| Planificación DFS (suite consolidada) | 408/408 pruebas reportadas |
| Integrador | 8/8 pruebas |
| Ensayo de velocidad de Fase 5 | 17/17 pruebas reportadas |
| Explorador MVP | 4/4 pruebas offline |
| Retroceso del MVP | 4 retrocesos en una prueba cinemática offline con orden inverso; validación en Gazebo pendiente de evidencia |

### Demostraciones en video

| Demostración | Video |
| --- | --- |
| Fase 2 — esquina en L | [![Fase 2](https://img.youtube.com/vi/r8THHahYMxA/0.jpg)](https://youtu.be/r8THHahYMxA) |
| Demostración adicional 1 | [![Video](https://img.youtube.com/vi/jaxRX7n6jys/0.jpg)](https://youtu.be/jaxRX7n6jys) |
| Demostración adicional 2 | [![Video](https://img.youtube.com/vi/NjzvYqvH7Hs/0.jpg)](https://youtu.be/NjzvYqvH7Hs) |

## 6. Entorno y ejecución

- Ubuntu 24.04, ROS 2 Jazzy y Gazebo Harmonic.
- TurtleBot3 Burger, Python 3, NumPy y `ros_gz_bridge`.
- Tópicos: `/scan`, `/odom`, `/clock` y `/cmd_vel` (`TwistStamped` en el explorador).

Desde la raíz del repositorio, cargar el entorno ROS en cada terminal. Ajustar la ruta del workspace si es diferente:

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
```

**Terminal 1 — Gazebo**

```bash
export TURTLEBOT3_MODEL=burger
export QT_QPA_PLATFORM=xcb
MODELOS="$(ros2 pkg prefix turtlebot3_gazebo)/share/turtlebot3_gazebo/models"
export GZ_SIM_RESOURCE_PATH="$MODELOS${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sim -r Integracion_Laberinto_Gazebo/mundos/primer_laberinto.sdf
```

**Terminal 2 — Puente ROS–Gazebo**

```bash
ros2 run ros_gz_bridge parameter_bridge \
  '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' \
  '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
  '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
  '/cmd_vel@geometry_msgs/msg/TwistStamped]gz.msgs.Twist'
```

**Terminal 3 — Diagnóstico y exploración**

```bash
ros2 topic info /cmd_vel --verbose
python3 -B navegacion_autonoma/planificacion/explorador_dfs_mvp.py \
  --duracion 10 --registro /tmp/dfs_pasivo.json
```

Verificar sensores, pose inicial, cero publicadores ROS de velocidad y un suscriptor correspondiente al puente. Solo entonces iniciar el movimiento:

```bash
python3 -B navegacion_autonoma/planificacion/explorador_dfs_mvp.py \
  --mover --duracion 900 --registro /tmp/dfs_mvp.json
```

Mantener un único escenario y una única autoridad de movimiento. Reiniciar el mundo antes de cada ensayo activo y pausar Gazebo ante comportamiento anómalo. Consultar la guía del MVP para el orden inverso y las pruebas offline.

## 7. Alcance y trabajo pendiente

Se ha demostrado la generación de escenarios, la navegación por maniobras y una exploración autónoma completa **hasta la salida** de un laberinto pequeño. Esto no implica que todas sus ramas hayan sido recorridas. El MVP no incorpora toda la infraestructura transaccional ni todos los controladores originales de forma literal. Queda pendiente validar físicamente los retrocesos del explorador, repetir los ensayos en otros laberintos, evaluar escenarios mayores y completar la integración transaccional. La optimización a 0,060 m/s se aplazó; el perfil convencional de seguimiento permanece en 0,030 m/s.
