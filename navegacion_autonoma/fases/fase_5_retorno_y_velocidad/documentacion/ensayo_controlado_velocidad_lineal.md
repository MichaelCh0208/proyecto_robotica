# Ensayo controlado de velocidad longitudinal

## Propósito y aislamiento

`codigo/ensayo_velocidad_lineal.py` es un nodo experimental independiente; no se importa ni se conecta al ejecutor DFS. Sin `--mover` solo registra `/scan` y `/odom`, crea el CSV y nunca crea publicador en `/cmd_vel`. Cada invocación activa ejecuta una sola secuencia y no reintenta tras un fallo.

El nodo reutiliza los ajustes bilaterales robustos `recta_pared_derecha`, `recta_pared_izquierda` y `paredes_compatibles` de Fase 2/Fase 5. Reutiliza también el offset del LiDAR, el requisito de cinco observaciones nuevas, la frescura de sensores, los límites laterales/angulares odométricos y el criterio de reposo existentes. La velocidad angular ordenada permanece siempre en cero.

## Escenario

Se añadió `navegacion_autonoma/escenarios_prueba/pasillo_prueba_velocidad.sdf`; los escenarios anteriores permanecen intactos. Tiene paredes interiores en y=±0.40 m, ancho libre de 0.80 m, paredes laterales continuas, pared terminal con cara interior en x=12.00 m, suelo de 30×3 m y TurtleBot3 Burger en `(0, 0, 0.01, yaw=0)`. Mantiene el paso físico de 0.001 s y `real_time_factor=1` de los escenarios de integración. El modelo incluido aporta el mismo LiDAR y dinámica del Burger, sin redefinirlos en este SDF.

El límite activo predeterminado es 2.00 m y el máximo configurable es 2.50 m; aun al máximo quedan 9.50 m antes de la pared terminal. Una fase de 20 s a 0.060 m/s representa 1.20 m y a 0.030 m/s 0.60 m, antes de efectos físicos; son productos nominales `v·t`, no distancias medidas. La pared terminal no se usa como evento para ordenar el frenado. El límite de distancia/tiempo produce la consigna cero con amplio espacio restante.

## Secuencias disponibles

| `--perfil` | Secuencia nominal |
|---|---|
| `diagnostico` | Solo observación; perfil predeterminado |
| `velocidad_003` | 0.030 m/s durante una fase y luego cero |
| `velocidad_006` | 0.060 m/s durante una fase y luego cero |
| `reduccion_006_0015` | 0.060, luego 0.015 m/s, luego cero |
| `reduccion_0015_cero` | 0.015 m/s, luego cero |
| `parada_006` | 0.060 m/s y orden explícita de cero |

El valor predeterminado de `--duracion-fase` es 20 s. Los límites máximos son 2.50 m y 75 s totales; hasta 5 s se reservan para confirmar reposo. Velocidades y perfiles son fijos para que la línea de ensayo no pueda exceder 0.060 m/s.

## Guardas

- El movimiento requiere `--mover`, cinco scans con stamps diferentes que confirmen dos paredes compatibles, robot detenido y centrado/alineado dentro de los criterios existentes de Fase 5.
- Antes de crear el publicador, debe no existir ningún publicador de `/cmd_vel`. Después, el único publicador ROS debe pertenecer al nodo de ensayo y debe existir un suscriptor del puente.
- `/scan` y `/odom` deben estar frescos (0.70 s), estructuralmente válidos y sus stamps de encabezado deben ser compatibles. Los scans duplicados no cuentan como muestras; stamps que retroceden invalidan la sesión.
- Antes de iniciar y durante el recorrido, el despeje frontal observado o su límite inferior por no-retorno debe superar el avance restante permitido más 0.55 m. `+inf` se guarda como ausencia de retorno con una cota de alcance; nunca se convierte en distancia medida.
- La geometría bilateral debe permanecer válida; se aborta ante pérdida de paredes, desviación lateral/angular, deriva odométrica, sensor obsoleto, autoridad perdida, distancia o duración límite.
- Tras pedir cero, se publica cero mientras el canal exista y el reposo solo se confirma con cinco muestras odométricas nuevas, velocidades dentro de los límites existentes y 0.8 s de reposo. Si falta evidencia, el resultado queda no verificable.
- Una excepción conserva su causa, solicita cero y deja el ensayo detenido; no hay reinicio automático.

Estos límites hacen que el ensayo tenga espacio y parada limitada para medir la respuesta; no constituyen por sí solos una certificación de frenado a 0.060 m/s. La separación disponible y el comportamiento real deben revisarse con Gazebo antes de cada sesión.

## CSV y análisis

Se escribe un archivo exclusivo por prueba (no se sobrescribe). Incluye ID/perfil, estado/motivo, secuencias y duplicados, stamps de encabezado de `/scan` y `/odom`, recepción monotónica, publicación monotónica, consignas, velocidades odométricas, pose, distancia frontal medida o cota por no-retorno y confirmación implícita por estado.

`tiempo_simulacion_s` y los stamps de sensores provienen de los encabezados publicados por Gazebo. `reloj_monotonico_s`, recepciones y publicación son del proceso local. Las frecuencias se calculan solo con stamps del mismo tópico; los tiempos de respuesta usan solo `time.monotonic`. La respuesta desde publicación a velocidad odométrica incluye adquisición, planificación, comunicación y dinámica; no debe llamarse latencia pura del puente.

`codigo/analizar_ensayo_velocidad.py` informa frecuencias de LiDAR/odometría, intervalos de comando, velocidad promedio, respuesta observable al 90% de cada cambio, desplazamiento entre la última odometría anterior al cero y el reposo confirmado, y desviación lateral/angular. Con `--graficas` genera velocidad solicitada/medida, avance y distancia frontal (o cota de alcance) contra tiempo monotónico.

## Ejecución experimental

En todas las terminales, cargar Jazzy y el workspace del Burger:

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger
export QT_QPA_PLATFORM=xcb
MODELOS="$(ros2 pkg prefix turtlebot3_gazebo)/share/turtlebot3_gazebo/models"
export GZ_SIM_RESOURCE_PATH="$MODELOS${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
cd ~/Documentos/GitHub/Personal/proyecto_robotica
```

Terminal 1, iniciar el único escenario:

```bash
gz sim -r navegacion_autonoma/escenarios_prueba/pasillo_prueba_velocidad.sdf
```

Terminal 2, usar los puentes establecidos para `/scan`, `/odom` y el `/cmd_vel` ROS `Twist` del ensayo independiente:

```bash
ros2 run ros_gz_bridge parameter_bridge \
  '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' \
  '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
  '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist'
```

Terminal 3, verificar tópicos y ejecutar primero la observación pasiva:

```bash
ros2 topic list -t
python3 -B navegacion_autonoma/fases/fase_5_retorno_y_velocidad/codigo/ensayo_velocidad_lineal.py \
  --perfil diagnostico --duracion-max 75
```

Para activar una condición, detener el nodo pasivo, reiniciar el escenario para devolver el robot a la pose inicial y ejecutar exactamente un perfil:

```bash
python3 -B navegacion_autonoma/fases/fase_5_retorno_y_velocidad/codigo/ensayo_velocidad_lineal.py --mover --perfil velocidad_003
python3 -B navegacion_autonoma/fases/fase_5_retorno_y_velocidad/codigo/ensayo_velocidad_lineal.py --mover --perfil velocidad_006
python3 -B navegacion_autonoma/fases/fase_5_retorno_y_velocidad/codigo/ensayo_velocidad_lineal.py --mover --perfil reduccion_006_0015
python3 -B navegacion_autonoma/fases/fase_5_retorno_y_velocidad/codigo/ensayo_velocidad_lineal.py --mover --perfil reduccion_0015_cero
python3 -B navegacion_autonoma/fases/fase_5_retorno_y_velocidad/codigo/ensayo_velocidad_lineal.py --mover --perfil parada_006
```

En cada repetición, confirmar antes que el robot aparece centrado, que los puentes están activos y que no existe otro publicador de `/cmd_vel`. Hacer al menos cinco repeticiones de cada perfil, reiniciando Gazebo entre ensayos. Interrumpir manualmente con Ctrl+C si el escenario o las lecturas no coinciden con el preflight.

Analizar cada CSV y guardar los gráficos fuera del código fuente:

```bash
python3 -B navegacion_autonoma/fases/fase_5_retorno_y_velocidad/codigo/analizar_ensayo_velocidad.py \
  navegacion_autonoma/fases/fase_5_retorno_y_velocidad/resultados/velocidad_006_<id>.csv \
  --graficas /tmp/velocidad_006_<id>.png
```

Las repeticiones deben compararse por perfil y escenario: frecuencia de sensores, intervalo de comando, velocidad solicitada y odométrica, respuesta observable, desplazamiento de frenado, desvíos, causa de parada y confirmación de reposo. DFS no habilita todavía el perfil de 0.060 m/s; esa decisión queda para revisar los registros reales.

