# Mundo experimental en L — Fase 2 (ROS 2 Jazzy, Gazebo Harmonic)

## Archivos

- `esquina_l.sdf`: escenario 3D con cinco segmentos de paredes y suelo; no incluye robot.
- `lanzar_esquina_l.launch.py`: inicia el escenario, genera el robot Burger desde el paquete `turtlebot3_gazebo` y establece los puentes de ROS.

## Instalacion

Colocar los dos archivos en `proyecto_robotica/navegacion_autonoma/escenarios/`.
No modifica `control_pasillo.py`, `prueba_giro_90.py` ni el mundo de Gazebo original.

## Lanzamiento

Primero cerrar las simulaciones Gazebo previas.

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger
export QT_QPA_PLATFORM=xcb
cd ~/Documentos/GitHub/Personal/proyecto_robotica
ros2 launch navegacion_autonoma/escenarios/lanzar_esquina_l.launch.py
```

En otra terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
ros2 topic list -t
ros2 topic echo /odom --once --field pose.pose
ros2 topic echo /scan --once --field ranges
```

Esperado: `/cmd_vel` del tipo `TwistStamped`, `/odom`, `/scan` y robot dentro de pasillo de 0.80 m de ancho.

## Convenciones de geometria

- Robot inicial: (x,y,yaw)=(0,0,0), mirando +X.
- Pasillo inicial: superficies interiores de paredes en y=+0.40 e y=-0.40 m.
- Apertura a izquierda comienza en x=2.20 m.
- Pared frontal: x=3.00 m.
- Nuevo pasillo hacia +Y y 0.80 m de ancho entre x=2.20 m y x=3.00 m.
- Centro longitudinal de giro teorico: (x,y)=(2.60,0.00) m.
- Envolvente de seguridad propuesta: radio 0.20 m (todavia debe verificarse).
- Las paredes tienen 0.08 m de espesor y 0.50 m de altura.

**No ejecutar el giro automatico ni el controlador de Fase 1 al inicio.** Primero validar el mundo y datos del LiDAR. El escenario no reemplaza las comprobaciones de seguridad del algoritmo.

### Nota de solucion de problemas

Si aparece una GUI sin robot, verificar `TURTLEBOT3_MODEL=burger`, que solo exista una instancia de Gazebo, y los mensajes de `ros_gz_sim create`.

La configuracion del puente proviene del launch oficial `spawn_turtlebot3.launch.py`.
