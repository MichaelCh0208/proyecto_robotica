# Exploración DFS experimental sin mapa

Copiar `navegacion_autonoma/` sobre la carpeta homónima del repositorio. Solo se añaden un módulo y una prueba; no se sustituye el ejecutor consolidado. Si Codex está editando el mismo nombre de archivo, conservar ambos antes de copiar.

El explorador conoce la geometría constructiva del integrador (paso de 1 m, pasillo de 0,8 m, spawn a 0,5 m fuera del borde) pero no las paredes, la matriz, el número de celdas ni la salida. Usa un DFS incremental sobre celdas estimadas por odometría y observa las aperturas con LiDAR en cada centro. Reutiliza `PlanificadorDFS`, el ajuste de paredes y la ley de control del núcleo de seguimiento. No utiliza el ejecutor transaccional completo ni los nodos ROS independientes de las fases anteriores. La clasificación de salida exige una región exterior abierta y hombros del portal. La geometría, el centrado y la clasificación son experimentales y sensibles a deriva y ruido.

## Ejecución

Con el entorno ROS y el GZ_SIM_RESOURCE_PATH habituales, desde la raíz del repositorio:

```bash
gz sim -r Integracion_Laberinto_Gazebo/mundos/primer_laberinto.sdf
```

En otra terminal:

```bash
ros2 run ros_gz_bridge parameter_bridge \
 '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' \
 '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
 '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
 '/cmd_vel@geometry_msgs/msg/TwistStamped]gz.msgs.Twist'
```

No dejar otros simuladores, puentes de movimiento ni controladores activos. Comprobar el tipo y número de endpoints de `/cmd_vel`.

```bash
python3 -B navegacion_autonoma/planificacion/explorador_dfs_mvp.py --duracion 10 --registro /tmp/dfs_pasivo.json
python3 -B navegacion_autonoma/planificacion/explorador_dfs_mvp.py --mover --duracion 900 --registro /tmp/dfs_mvp.json
```

Ejecutar primero el diagnóstico pasivo. El modo activo debe comenzar en la pose original del mundo, no desde una posición anterior. `--orden inverso` permite recorrer otras ramas primero, solo después de reiniciar el mundo. Ante comportamiento anómalo, pausar Gazebo inmediatamente. El registro distingue salida detectada y parada confirmada; una salida sin parada confirmada no es un resultado completo. El control usa 0,03 m/s normal, 0,015 m/s de precaución, límite angular 0,30 rad/s en giro. No incorpora 0,06 m/s.

## Pruebas offline

```bash
python3 -B navegacion_autonoma/planificacion/tests/test_explorador_dfs_mvp.py
```

Cuatro pruebas pasaron con rayos ideales calculados a partir del SDF en el banco de pruebas (el explorador no lee el SDF). Orden normal: salida en 277,3 s, cinco celdas y cero retrocesos. Orden inverso: salida en 683,4 s, nueve celdas y cuatro retrocesos. También se comprobó rechazo de scan inválido y mundo vacío. No se ejecutó ROS ni Gazebo; no es una validación de física, comunicación, ruido o seguridad real. Los tiempos son de simulación cinemática ideal, no una garantía. El módulo no está validado para otros tamaños o geometrías. El modo de retorno por retícula no equivale a integrar los controladores transaccionales de fase 5.
