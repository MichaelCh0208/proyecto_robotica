# Integrador de laberintos para Gazebo

![Laberinto de 15 × 15 generado y visualizado en Gazebo](imagenes/laberinto_15x15_gazebo.png)

*Laberinto de 15 × 15 con el TurtleBot3 Burger situado frente a la entrada.*

Subsistema independiente del generador y de la navegación autónoma DFS. Convierte el NPZ del generador en un mundo SDF 1.9 con el TurtleBot3 Burger incluido. Requiere Python 3 y NumPy; para visualizar, Gazebo Harmonic y el modelo `turtlebot3_burger` instalado. No necesita ROS para convertir o probar la geometría.

## 1. Instalar

Mantener la carpeta `Integracion_Laberinto_Gazebo/` en la raíz de `proyecto_robotica/`, junto a `generador_laberinto/` y `navegacion_autonoma/`. No sustituir ninguna de esas carpetas. No hay cambios al generador ni a DFS.

## 2. Ejecutar las pruebas (desde la raíz)

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -B -m unittest discover -s Integracion_Laberinto_Gazebo/tests -p 'test_*.py' -v
```

## 3. Generar un laberinto compatible (opcional)

```bash
python3 -B Integracion_Laberinto_Gazebo/generar_compatible.py \
  --filas 5 --columnas 5 --semilla 42 \
  --salida Integracion_Laberinto_Gazebo/mundos/nuevo_laberinto.npz
```

El generador original puede abrir puertos en bandas pares de 0.20 m. El auxiliar reintenta la generación hasta encontrar un laberinto con ambas aberturas de 0.80 m; no altera la matriz seleccionada. Si se usa un NPZ existente que no cumple las condiciones, el conversor lo rechaza con un diagnóstico. No sobrescribe NPZ existentes.

## 4. Convertir a SDF

```bash
python3 -B Integracion_Laberinto_Gazebo/convertir_laberinto_sdf.py \
  --entrada Integracion_Laberinto_Gazebo/mundos/nuevo_laberinto.npz \
  --mundo Integracion_Laberinto_Gazebo/mundos/nuevo_laberinto.sdf
```

También se puede pasar `generador_laberinto/escenarios/laberinto.npz` si es compatible. El conversor produce un SDF y un JSON de referencia experimental. Ambos se conservan por defecto; `--sobrescribir` permite reemplazarlos explícitamente. Los parámetros se leen de `configuracion.json` (puede indicarse otra ruta con `--config`).

## 5. Abrir el mundo de ejemplo incluido

No abrir una segunda simulación con los mismos tópicos durante el ensayo DFS actual. Finalizar esa prueba y detener sus puentes antes de abrir este mundo.

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger
export QT_QPA_PLATFORM=xcb
MODELOS="$(ros2 pkg prefix turtlebot3_gazebo)/share/turtlebot3_gazebo/models"
export GZ_SIM_RESOURCE_PATH="$MODELOS${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sim -r Integracion_Laberinto_Gazebo/mundos/ejemplo_5x5.sdf
```

Para abrir el laberinto de 15 × 15, cerrar primero el escenario anterior y ejecutar:

```bash
gz sim -r Integracion_Laberinto_Gazebo/mundos/laberinto_15x15.sdf
```

Para el mundo propio, sustituir la ruta final por `Integracion_Laberinto_Gazebo/mundos/nuevo_laberinto.sdf`.

## 6. Validación visual y límites

El ejemplo tiene matriz 7×7, 9 celdas lógicas, 3.20×3.20 m, 30 celdas de pared agrupadas en 7 cajas. Entrada (5,0), salida (1,6); pose inicial (-0.5, 0.6, 0.01) con yaw 0. El JSON contiene la verdad de referencia, **no debe suministrarse al DFS**. La zona de entrada exterior es libre, no se ha añadido un corredor de aproximación artificial; el ingreso autónomo se ha validado posteriormente con la versión MVP en el laberinto de 5 × 5. Altura de pared de 0.40 m y pose libre nominal: comprobar el modelo real, el plano del LiDAR y las colisiones en Gazebo. Los mundos de 5 × 5 y 15 × 15 se han abierto en Gazebo; la exploración autónoma completa se ha demostrado únicamente en el de 5 × 5. La agrupación es voraz por número de celdas, no una optimización global de cajas ni de rendimiento del simulador.

Verificar primero la vista superior, el suelo, el robot orientado hacia la entrada, las aperturas y las colisiones. Luego verificar `/scan` y `/odom` con los puentes habituales, sin movimiento. No lanzar DFS activo hasta completar su propia validación.

## 7. Resultados experimentales

| Parámetro | 5 × 5 | 15 × 15 |
| --- | ---: | ---: |
| Matriz binaria | 7 × 7 | 27 × 27 |
| Celdas lógicas | 9 | 169 |
| Dimensiones físicas | 3,2 × 3,2 m | 13,2 × 13,2 m |
| Celdas de pared | 30 | 390 |
| Cajas generadas | 7 | 102 |
| Reducción de cajas | 76,67 % | 73,85 % |

La reducción corresponde al número de elementos geométricos, no a una medición del rendimiento del simulador.
