# Requisitos del integrador: laberinto Python → Gazebo

> **Destinatario:** integrante responsable de la integración con Gazebo.
> **Objetivo:** convertir un laberinto existente en un mundo SDF con el TurtleBot3 Burger listo para comenzar la exploración.
> **Alcance:** generación del escenario y ubicación inicial del robot; **no** incluye navegación, control de movimiento ni DFS.
## 1. ¿Qué debe hacer el programa?

Recibir un laberinto generado previamente, interpretar su matriz binaria y **construir automáticamente un mundo compatible con Gazebo Harmonic**. En todas las posiciones donde la matriz contenga `1` debe colocar un **cubo sólido**; las posiciones con `0` deben permanecer libres. También debe colocar **un único TurtleBot3 Burger en la casilla marcada como entrada**, mirando hacia el interior del laberinto.

![Interpretación de la matriz binaria](imagenes/01_matriz_binaria.png)

### Reglas de construcción

- **`1` = pared:** crear un cubo estático con representación visual y colisión física. El LiDAR debe poder detectar sus caras.
- **`0` = espacio libre:** no colocar ningún cubo; debe existir suelo transitable.
- **Entrada y salida:** son índices `(fila, columna)` de celdas con valor `0`, situadas en el borde de la matriz. **No deben bloquearse** con paredes adicionales.
- **Una sola escala `L`:** cada celda representa una superficie cuadrada de `L × L` metros; cada cubo ocupa `L × L × L` metros. El ancho libre de un pasillo de una celda es exactamente `L`.
- **Celdas contiguas:** los cubos vecinos se tocan por sus caras, sin huecos ni separaciones.
- **Bordes:** utilizar los `1` de la matriz para construir el perímetro; no cerrar las aberturas con muros extra.

![Relación entre cubos y ancho libre](imagenes/02_cubos_y_ancho_pasillo.png)

**Decisión geométrica acordada:** utilizar inicialmente `L = 0.80 m`, pero el programa debe permitir cambiar este valor. Por ejemplo, con `L = 1.00 m` los cubos serán de `1 × 1 × 1 m` y los pasillos de una casilla tendrán 1 m de ancho libre. En intersecciones o espacios de varias celdas libres, la superficie disponible puede ser mayor que `L`.

## 2. ¿Qué parámetros debe recibir?

| Parámetro | ¿Qué representa? | Valor o requisito |
|---|---|---|
| `archivo_laberinto` | Archivo generado por Python | Ruta a un `.npz` existente; **obligatorio** |
| `ancho_pasillo` o `L` | Ancho libre de una celda y lado de cada cubo | **0.80 m** por defecto; modificable y positivo |
| `archivo_salida` | Destino del mundo generado | Ruta a un `.sdf` |
| `origen_x`, `origen_y` | Posición de referencia del laberinto en Gazebo | `(0, 0)` por defecto; modificable |
| `modelo_robot` | Robot a incluir en el escenario | `turtlebot3_burger` |
| `nombre_mundo` | Identificador del mundo de Gazebo | `default` por defecto |

### Formato existente de entrada

El generador guarda un archivo **NumPy `.npz`** con las claves exactas siguientes:

| Clave en `.npz` | Contenido |
|---|---|
| `matriz` | Arreglo bidimensional; `0` = libre, `1` = pared |
| `entrada` | Dos índices enteros `[fila, columna]` |
| `salida` | Dos índices enteros `[fila, columna]` |

**Importante:** el integrador debe utilizar la matriz recibida, **sin generar otro laberinto**. Las dimensiones se obtienen de `matriz.shape`: no deben fijarse en un tamaño específico. Las coordenadas de entrada y salida son **índices**, no distancias en metros.

## 3. ¿Cómo convertir las posiciones de la matriz a Gazebo?

Para que las paredes, el robot y la salida coincidan, todas las posiciones deben usar **la misma transformación geométrica**.

Convención propuesta, compatible con los ejemplos que hemos venido trabajando:

- Las columnas aumentan hacia **+X** de Gazebo.
- Las filas aumentan hacia **−Y** de Gazebo (la primera fila se dibuja arriba).
- `(origen_x, origen_y)` representa la esquina exterior inferior izquierda del laberinto.

Si la matriz tiene `F` filas, el centro de la celda `(f, c)` se ubica en:

$$
x = origen_x + (c + 0.5)L
$$

$$
y = origen_y + (F - f - 0.5)L
$$

Para cada `1`, el cubo tendrá dimensiones `(L, L, L)` y su centro vertical estará a **`z = L/2`**, suponiendo suelo a `z = 0`.

## 4. Posición y orientación inicial del robot

El TurtleBot3 debe aparecer **en el centro de la misma celda marcada como `entrada`**, no en una casilla interior distinta. Debe quedar apoyado sobre el suelo, libre de colisiones y orientado hacia la conexión transitable al interior.

![Ubicación y orientación inicial en una entrada superior](imagenes/03_robot_en_entrada.png)

El ángulo inicial (`Yaw`) depende del borde en el que esté la entrada:

| Entrada en el borde… | Orientación hacia el interior | `Yaw` inicial |
|---|---|---|
| Izquierdo | +X | `0` rad |
| Derecho | −X | `π` rad |
| Superior | −Y | `−π/2` rad |
| Inferior | +Y | `+π/2` rad |

El generador actual crea entradas en los bordes **superior o izquierdo**, pero el integrador debería admitir los cuatro casos. Si la entrada está en una esquina o no tiene una celda transitable conectada hacia el interior, debe reportar un error: la orientación sería ambigua o inválida.

**Altura inicial:** utilizar la pose vertical correcta del modelo Burger sobre el suelo; **no confundir** esa altura de aparición con `L/2`, que corresponde únicamente a los cubos.

## 5. ¿Qué archivos y resultados debe generar?

![Entradas y productos del integrador](imagenes/04_entradas_y_salidas.png)

**Entregable obligatorio:** un archivo `*.sdf` listo para abrir en Gazebo Harmonic que incluya:

- Suelo bajo todas las celdas del laberinto, la entrada y el área inmediatamente exterior a la salida.
- Un bloque cúbico estático, visible y con colisión, por cada `1` de la matriz (o una geometría optimizada **exactamente equivalente**).
- Un único TurtleBot3 Burger en la entrada y con el `Yaw` calculado.
- Iluminación, física y complementos necesarios para que funcionen `/scan`, `/odom` y `/cmd_vel`, con los puentes ROS 2 ↔ Gazebo que ya usamos.
- La abertura de salida libre y transitable, sin señalarla al controlador DFS.

**Entregable recomendado:** un archivo auxiliar `*.json` con el nombre del laberinto, valor de `L`, dimensiones del mundo, posición inicial del robot, coordenadas métricas de la salida y una zona de llegada para evaluación. Estos datos se reservan para validación externa: **no se entregan al robot ni a DFS**.

El programa debe indicar al finalizar la ruta del `.sdf`, tamaño de la matriz, cantidad de cubos creados y pose inicial del robot. **No debe sobrescribir el `.npz` original**.

## 6. Comprobaciones mínimas antes de entregar

- [ ] Leer correctamente `matriz`, `entrada` y `salida` del archivo `.npz`.
- [ ] Verificar que solo haya `0` y `1` y que entrada/salida sean celdas libres del borde.
- [ ] Verificar que exista conexión transitable entre entrada y salida (para validar el mundo, sin revelar rutas a DFS).
- [ ] Colocar cubos **`L × L × L`** en todas las posiciones con `1`; no colocar cubos en los `0`.
- [ ] Comprobar en Gazebo que el ancho libre de los pasillos de una celda corresponda a `L`.
- [ ] Confirmar que el TurtleBot3 comienza **en la celda de entrada, orientado hacia dentro**, sin colisiones.
- [ ] Confirmar que la salida queda abierta y que el robot puede abandonarla sobre suelo.
- [ ] Confirmar que Gazebo carga el mundo y que el LiDAR percibe las paredes.

## 7. Detalles adicionales que conviene acordar

1. **Suelo fuera del perímetro:** debe extenderse al menos lo suficiente para soportar la huella del robot cuando está en la celda de entrada y cuando termina de salir; sugerencia inicial: **una celda `L` adicional** alrededor del contorno, sin añadir paredes.
2. **Validación del ancho:** antes de escoger valores de `L` menores que 0.80 m, comprobar que el TurtleBot3 tenga espacio para avanzar y girar con margen de seguridad. Como orientación geométrica, `L ≥ 2(R + ε)` para el radio conservador de giro `R` y margen `ε` cuando el robot está centrado.
3. **Rendimiento:** en laberintos grandes habrá muchos cubos; en una versión posterior se pueden fusionar bloques contiguos manteniendo **idénticas caras visibles y superficies de colisión**.
4. **Detección de meta:** aclarar cómo un evaluador externo declarará que el robot salió. La celda `salida` no debe transformarse en una ruta conocida por el controlador.

---

**Resultado esperado:** al cambiar el `.npz` o el valor `L`, el programa genera otro mundo SDF correcto sin editar manualmente los muros ni la posición inicial del Burger.
