# Generador de laberintos en Python

> **Etapa del proyecto:** generación, visualización y almacenamiento de escenarios.
> **Integración con Gazebo:** pendiente; este programa **no** genera mundos SDF ni inicia una simulación.

## 1. Objetivo

Generar laberintos aleatorios mediante **búsqueda en profundidad (DFS) con retroceso**, representarlos en una matriz binaria y conservar cada escenario junto con las coordenadas de su entrada y salida. Los archivos guardados podrán utilizarse posteriormente para construir entornos reproducibles en Gazebo y comparar métodos de navegación del TurtleBot3.

El algoritmo de generación trabaja sobre una cuadrícula de celdas lógicas; después transforma sus paredes y conexiones en una matriz binaria.

## 2. Requisitos y ejecución

- Python 3.
- NumPy.

Instalar la dependencia:

```bash
python -m pip install numpy
```

Ejecutar el generador:

```bash
python generar_laberinto.py
```

Por defecto, `main()` crea un objeto `Laberinto(15, 15)`, genera el escenario, muestra su matriz numérica y lo dibuja en la terminal. También guarda automáticamente un archivo dentro de `escenarios/`.

Para usar otras dimensiones, modifica los argumentos de `Laberinto(15, 15)` en `main()`. **Las dimensiones deben ser enteros de al menos 3**, ya que la primera y la última fila/columna de la matriz lógica se reservan como borde.

## 3. Representaciones utilizadas

### 3.1. Matriz lógica

`Crear_Matriz()` crea un arreglo NumPy con forma `(filas, columnas, 5)` e inicializa todas sus entradas en `1`.

Cada celda contiene cinco indicadores:

| Índice | Significado | Valor `1` | Valor `0` |
|---|---|---|---|
| `0` | Pared superior | Cerrada | Abierta |
| `1` | Pared inferior | Cerrada | Abierta |
| `2` | Pared izquierda | Cerrada | Abierta |
| `3` | Pared derecha | Cerrada | Abierta |
| `4` | Estado de visita | No visitada | Visitada |

El algoritmo recorre únicamente las celdas interiores. Cuando avanza a una celda vecina no visitada, marca la visita y abre las dos caras correspondientes de la pared compartida.

### 3.2. Generación con DFS y retroceso

`Construir_Laberinto_Logico()` utiliza una **pila (`stack`)**:

1. Parte de la celda inicial `(1, 1)`.
2. Calcula las celdas vecinas en las cuatro direcciones.
3. Filtra las que están dentro de la región interior y aún no han sido visitadas.
4. Elige aleatoriamente una vecina válida, abre el paso entre ambas y la añade a la pila.
5. Si no quedan vecinas disponibles, retrocede retirando la última celda de la pila.
6. Finaliza cuando la pila queda vacía.

Este procedimiento forma un árbol de conexiones entre las celdas lógicas interiores: todas quedan conectadas y **no se crean ciclos interiores** en la estructura generada.

### 3.3. Matriz binaria

`Construir_matrizBid()` convierte la estructura lógica en una matriz bidimensional de ceros y unos:

| Valor | Interpretación |
|---|---|
| `0` | Espacio transitable (pasillo o abertura) |
| `1` | Pared |

Las dimensiones se calculan mediante:

```text
filas_binarias    = 2 * filas - 3
columnas_binarias = 2 * columnas - 3
```

Por ejemplo, `Laberinto(15, 15)` produce una matriz binaria de **27 × 27**. Estas dimensiones corresponden a celdas de la matriz, **no a metros**.

### 3.4. Entrada y salida

`Abrir_Entrada_Salida()` selecciona aberturas en el perímetro de la matriz binaria y verifica que conecten con una celda transitable.

- La **entrada** se selecciona en el borde izquierdo o superior.
- La **salida** se selecciona en el borde derecho o inferior.

Las coordenadas siguen la convención `(fila, columna)` y se almacenan en orden fijo:

```python
coordenadas[0]  # Entrada
coordenadas[1]  # Salida
```

`Crear_Laberinto_Bid()` devuelve dos elementos: la matriz binaria y una **copia** de la lista de coordenadas. De este modo, los datos de generaciones anteriores no cambian cuando se vuelve a utilizar el mismo objeto.

## 4. Funciones principales

| Método                         | Propósito                                                         |
| ------------------------------ | ----------------------------------------------------------------- |
| `Crear_Matriz()`               | Crear una matriz lógica inicial con todas las paredes cerradas.   |
| `Calcular_Vecinos()`           | Obtener los cuatro vecinos candidatos de una celda lógica.        |
| `Verificar_Vecinos()`          | Filtrar vecinos interiores todavía no visitados.                  |
| `Construir_Laberinto_Logico()` | Generar las conexiones aleatorias con DFS y retroceso.            |
| `Construir_matrizBid()`        | Convertir las conexiones a un arreglo bidimensional de `0` y `1`. |
| `Vecinos_Entrada_Salida()`     | Obtener los vecinos interiores de una celda del borde.            |
| `Abrir_Entrada_Salida()`       | Abrir y registrar dos accesos conectados a los pasillos.          |
| `Crear_Laberinto_Bid()`        | Coordinar la generación y devolver matriz y coordenadas.          |
| `Guardar_Laberinto()`          | Guardar un escenario en un archivo comprimido `.npz`.             |
| `Mostrar_Matriz()`             | Imprimir los valores numéricos de la matriz binaria.              |
| `Dibujar_Matriz()`             | Dibujar el laberinto en consola utilizando `█` para paredes.      |
| `main()`                       | Ejecutar generación, guardado y visualización.                    |


## 5. Guardado del laberinto

La función `Guardar_Laberinto(nombre, tupla)` permite almacenar la matriz binaria y las coordenadas de entrada y salida en un archivo comprimido `.npz`, utilizando `numpy.savez_compressed()`.

El archivo contiene tres elementos:

| Clave | Contenido |
|---|---|
| `matriz` | Matriz binaria del laberinto. |
| `entrada` | Coordenadas de entrada `(fila, columna)`. |
| `salida` | Coordenadas de salida `(fila, columna)`. |

La función `main()` genera un solo laberinto por ejecución y lo guarda automáticamente en la carpeta `escenarios/`, con el nombre `laberinto.npz`.

Si el archivo ya existe, se reemplaza por el nuevo laberinto generado. De esta manera, se conserva un único escenario con ese nombre, sin crear archivos numerados automáticamente.

### 5.1. Generación y almacenamiento

El proceso ejecutado por `main()` consiste en:

1. Crear un objeto de la clase `Laberinto`.
2. Generar una distribución aleatoria de pasillos.
3. Obtener la matriz binaria y las coordenadas de entrada y salida.
4. Guardar la información en `escenarios/laberinto.npz`.
5. Mostrar la matriz y su representación visual en la terminal.

Para ejecutar el generador:

```bash
python generar_laberinto.py
```

Cada ejecución produce una nueva distribución aleatoria y reemplaza el archivo `laberinto.npz` anterior.

### 5.2. Recuperación del laberinto

Podemos recuperar la información almacenada mediante `numpy.load()`:

```python
import numpy as np

with np.load("escenarios/laberinto.npz") as datos:
    matriz = datos["matriz"]
    entrada = tuple(datos["entrada"])
    salida = tuple(datos["salida"])

print("Dimensiones:", matriz.shape)
print("Entrada:", entrada)
print("Salida:", salida)
```

Este procedimiento permite recuperar exactamente la distribución almacenada sin necesidad de generar nuevamente el laberinto.

La ruta indicada supone que el programa se ejecuta desde la carpeta que contiene `escenarios/`.

## 6. Organización del proyecto

```text
generador_laberintos/
├── generar_laberinto.py
├── README.md
└── escenarios/
    └── laberinto.npz
```

- `generar_laberinto.py`: contiene la clase `Laberinto` y la función `main()` encargada de generar, guardar y visualizar el escenario.
- `README.md`: documenta el funcionamiento del generador.
- `escenarios/laberinto.npz`: almacena la matriz binaria y sus coordenadas de entrada y salida.

El archivo `.npz` servirá como entrada para una etapa posterior, en la que se construirá el entorno físico del laberinto en Gazebo.

## 8. Alcance y siguientes etapas

**Implementado:** generación aleatoria, matriz lógica, conversión binaria, entrada y salida, visualización, generación repetida sobre un mismo objeto, y almacenamiento de escenarios.

**Pendiente para Gazebo:** definir dimensiones físicas de cada celda y muro; transformar índices `(fila, columna)` en posiciones `(x, y, z)`; generar un mundo SDF con geometrías y colisiones; ubicar el TurtleBot3 de forma segura; y preparar el lanzamiento en ROS 2 Jazzy y Gazebo Harmonic.

> **Nota:** el archivo `.npz` conserva el escenario, pero Gazebo no lo interpreta directamente como un mundo. El conversor a SDF se desarrollará por separado.
