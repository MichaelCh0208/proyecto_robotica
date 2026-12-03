# Fase 1 — Control autónomo en un pasillo recto

**Proyecto:** Navegación autónoma de un TurtleBot3 Burger en laberintos simulados  
**Entorno:** Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic  
**Estado:** Fase 1 validada funcionalmente en un pasillo recto simulado; no validada aún en giros, cruces o laberintos completos.

> **Propósito.** Registrar el **razonamiento anterior a la implementación**, las ecuaciones obtenidas paso a paso, los ensayos que las contrastaron, las decisiones tomadas al revisar el controlador y los límites de lo observado. No es un manual de programación. Los giros, las intersecciones y DFS corresponden a fases posteriores. Las ilustraciones geométricas son **esquemas construidos para explicar deducciones**; las gráficas de datos reproducen las mediciones indicadas en las tablas.


## Índice

1. [Planteamiento y escenario](#1-planteamiento-y-escenario)
2. [Percepción: qué puede medir el LiDAR](#2-percepción-qué-puede-medir-el-lidar)
3. [Deducción del error lateral](#3-deducción-del-error-lateral)
4. [Deducción del error angular](#4-deducción-del-error-angular)
5. [Geometría de seguridad y espacio lateral](#5-geometría-de-seguridad-y-espacio-lateral)
6. [Caracterización del frenado](#6-caracterización-del-frenado)
7. [Distancia frontal y ubicación del LiDAR](#7-distancia-frontal-y-ubicación-del-lidar)
8. [Deducción de la ley de control](#8-deducción-de-la-ley-de-control)
9. [Filtros, tolerancias y condiciones de parada](#9-filtros-tolerancias-y-condiciones-de-parada)
10. [Experimentos de validación](#10-experimentos-de-validación)
11. [Problemas encontrados y decisiones tomadas](#11-problemas-encontrados-y-decisiones-tomadas)
12. [Conclusiones y límites de la fase](#12-conclusiones-y-límites-de-la-fase)
13. [Anexo: ecuaciones y correspondencia con el código](#13-anexo-ecuaciones-y-correspondencia-con-el-código)

---

## 1. Planteamiento y escenario

### 1.1. Problema que queríamos resolver

Antes de intentar explorar un laberinto, necesitábamos resolver un caso más sencillo y comprobable: **hacer avanzar al robot por un pasillo recto, recuperar el centro cuando estuviera desplazado y detenerlo antes de la pared del fondo**. Trabajar primero en este escenario nos permitió separar los errores de percepción de los errores de control.

Definimos cuatro situaciones progresivas: robot centrado y alineado; robot desplazado lateralmente; robot girado respecto al pasillo; y robot desplazado y girado al mismo tiempo. Para cada situación analizamos qué debería medir el LiDAR, qué acción esperaríamos del controlador y si la ejecución realmente seguía ese razonamiento.

![Panorama conceptual de la fase](imagenes/cuatro_situaciones_navegacion.png)

### 1.2. Escenario en Gazebo

No se pretendía calcular una trayectoria usando el mapa: **el robot reaccionaba a sus observaciones locales**. La odometría se empleó como referencia auxiliar y para comprobar que llegaban datos actualizados, no para suministrar al controlador las coordenadas conocidas de las paredes.

| Parámetro | Valor establecido | Descripción |
|---|---|---|
| Ancho del pasillo ($M$) | 0.80 m | Distancia libre entre las paredes laterales del pasillo. |
| Velocidad lineal habitual ($v_{\mathrm{nom}}$) | 0.05 m/s | Velocidad de avance durante el seguimiento normal. |
| Velocidad lineal de precaución ($v_{\mathrm{prec}}$) | 0.025 m/s | Velocidad reducida cuando existe poco margen lateral de seguridad. |
| Velocidad angular máxima ($\omega_{\mathrm{max}}$) | 0.30 rad/s | Límite de velocidad de giro para corregir la orientación. |
| Radio de seguridad ($R$) | 0.15 m | Radio conservador de la envolvente del robot. |
| Margen adicional de seguridad ($\varepsilon$) | 0.05 m | Distancia lateral adicional que se procura mantener respecto a las paredes. |
  
### 1.3. Meta geométrica: detenerse a la mitad del ancho del pasillo

Nuestra primera propuesta fue usar la mitad del ancho del pasillo como distancia de separación respecto a la pared del fondo:

$$
\boxed{d_{\mathrm{centro,obj}}=\frac M2=0.40\,\mathrm m.}
$$

![Objetivo de parada a M/2](imagenes/01_escenario.png)

**Cómo interpretar la figura.** La marca verde representa la ubicación geométrica deseada del **centro de referencia del robot**; no es todavía el valor que debe marcar el LiDAR. Más adelante añadimos un margen frontal y una compensación por la posición del sensor. Por eso **el controlador no intenta llevar la lectura láser exactamente a 0.40 m**.

---

## 2. Percepción: qué puede medir el LiDAR

### 2.1. Sentido de los ángulos y elección de rayos

En nuestro robot, un ángulo de $0^\circ$ del barrido corresponde aproximadamente al frente del sensor, $90^\circ$ apunta a la izquierda y $270^\circ$ a la derecha. Para la estimación de orientación seleccionamos inicialmente dos rayos dirigidos hacia la misma pared izquierda: **60° y 120°**.

![Rayos del LiDAR a 60 y 120 grados](imagenes/04_rayos_orientacion.png)

**Qué muestra la figura.** El rayo de 60° mira hacia adelante-izquierda, el de 120° hacia atrás-izquierda y el de 90° es la referencia lateral. Como tienen diferentes componentes longitudinales, los dos rayos permiten inferir la inclinación aparente de la pared. Los ángulos se miden **desde el frente del robot**, no desde la línea vertical dibujada.

No basta con afirmar que los rayos «apuntan a la izquierda»: hay que comprobar que ambos intersecten **el mismo tramo recto de pared**.

En un mensaje `LaserScan`, el índice se obtiene a partir del ángulo solicitado:

$$
\boxed{i=\mathrm{round}\left(\frac{\theta_{\mathrm{pedido}}-\theta_{\min}}{\Delta\theta}\right),\qquad
\theta_{\mathrm{real}}=\theta_{\min}+i\Delta\theta.}
$$

En nuestro simulador, los índices seleccionados correspondían aproximadamente a **60.137°** y **120.273°**, no a 60° y 120° exactos. Usar $\theta_{\mathrm{real}}$ evita incorporar una pequeña discrepancia geométrica en la conversión de coordenadas.

### 2.2. Primer inconveniente: las lecturas no eran constantes

Con el robot quieto también cambiaban ligeramente las distancias, aunque el entorno y la pose física no se modificaran. Para distinguir fluctuación del sensor de movimiento real, se repitieron muestras del mismo corredor en al menos dos posiciones longitudinales. Las estadísticas siguientes corresponden a **dos experimentos distintos**, por lo que no deben mezclarse como si hubieran ocurrido en una única captura.

**Experimento A: 20 barridos, robot detenido tras una prueba, a unos 0.64 m del fondo según el LiDAR.**

| Sector | Mediana (m) | Desviación estándar (m) |
|---|---:|---:|
| Frente 0° | 0.6418 | 0.0096 |
| Izquierda 90° | 0.4015 | 0.0105 |
| Derecha 270° | 0.4017 | 0.0084 |
| Frente, mediana espacial de cinco rayos | 0.6382 | 0.0050 |

![Ruido observado con el robot inmóvil](imagenes/19_ruido_lidar.png)

**Lectura de la gráfica:** la serie azul corresponde a la mediana espacial de cinco rayos frontales y la naranja a un único rayo 0°. Para estas veinte muestras, la dispersión de la mediana espacial fue menor, aunque ambas series muestran variaciones. Esto motivó filtrar antes de utilizar las mediciones en el controlador.

**Experimento B: nueva posición detenida, alrededor de 0.79 m del fondo según el LiDAR.**

| Sector | Mediana (m) | Desviación estándar (m) |
|---|---:|---:|
| Frente 0° | 0.7864 | 0.0079 |
| Izquierda 90° | 0.3953 | 0.0091 |
| Derecha 270° | 0.3993 | 0.0098 |
| Frente, mediana espacial de cinco rayos | 0.7869 | 0.0041 |

Los dos experimentos muestran que el nivel de dispersión no puede atribuirse a un único valor aislado. La mediana se seleccionó por su **robustez frente a observaciones extremas**; no garantiza por sí sola ausencia de sesgo ni reacción instantánea.

### 2.3. Filtrado elegido

La implementación combinó dos niveles:

1. **Mediana espacial por sector:** se emplean cinco rayos vecinos para las distancias lateral izquierda, lateral derecha y frontal.
2. **Mediana temporal:** para el error lateral, el error angular y la distancia frontal se guardan los cinco últimos barridos y se utiliza su mediana.

$$
\boxed{\widetilde z(t)=\mathrm{mediana}\left\lbrace z(t),z(t-1),\ldots,z(t-4)\right\rbrace.}
$$

El segundo filtrado reduce fluctuaciones, pero introduce un compromiso: el resultado puede reaccionar con más demora frente a cambios reales. Por ello las comprobaciones de emergencia emplean también datos recientes del barrido actual, sin confiar exclusivamente en la mediana temporal.

---
## 3. Deducción del error lateral

### 3.1. Hipótesis geométrica

Supongamos inicialmente que el pasillo es recto y el robot está alineado con él. Denotamos por $d_i$ la distancia a la pared izquierda y por $d_d$ la distancia a la derecha, medidas desde el sensor. Cuando está centrado:

$$
 d_i=d_d=\frac M2.
$$

Si el robot se desplaza hacia **su derecha** una cantidad $e_y$, aumenta la distancia a la pared izquierda y disminuye la distancia a la derecha:

$$
 d_i=\frac M2+e_y,\qquad d_d=\frac M2-e_y.
$$

Restamos las dos expresiones:

$$
\begin{aligned}
 d_i-d_d&=\left(\frac M2+e_y\right)-\left(\frac M2-e_y\right)\\
 &=2e_y.
\end{aligned}
$$

Despejando obtenemos la ecuación que utilizamos:

$$
\boxed{e_y\approx\frac{d_i-d_d}{2}.}\qquad\text{(1)}
$$

![Deducción geométrica del error lateral](imagenes/02_error_lateral.png)

**Lectura de la figura:** si el robot se acerca a la pared derecha, el espacio de su izquierda aumenta. Al restar izquierda menos derecha obtenemos un número positivo; si se aproxima a la pared izquierda, el resultado es negativo. Así fijamos una convención sin ambigüedad.


>**Convención de signos:** el error lateral se considera positivo cuando el robot está desplazado hacia la derecha del pasillo y negativo cuando está desplazado hacia la izquierda. Esta convención se establece respecto a la dirección de avance del robot, no respecto a las coordenadas globales de Gazebo.


### 3.2. ¿Qué ocurre cuando el robot está girado?

![Proyección de las mediciones laterales al girar](imagenes/proyeccion_angular.png)

**Proceso geométrico ilustrado.** La distancia a lo largo de un rayo inclinado es la hipotenusa del triángulo que forma el rayo con la perpendicular a la pared; su componente perpendicular vale $r\cos(e_\theta)$. De esta observación surgió la necesidad de medir también orientación y no interpretar la diferencia de dos rayos laterales como un error exacto en cualquier ángulo.

La deducción anterior supone que el haz lateral mide aproximadamente la separación perpendicular a la pared. Si el robot forma un pequeño ángulo $e_\theta$ con un pasillo de paredes paralelas, idealmente:

$$
 r_i\cos(e_\theta)=\frac M2+e_y,\qquad
 r_d\cos(e_\theta)=\frac M2-e_y,
$$

de donde:

$$
\boxed{e_y=\frac{r_i-r_d}{2}\cos(e_\theta).}\qquad\text{(2)}
$$

Para $e_\theta$ pequeño, $\cos(e_\theta)\approx1$ y recuperamos la ecuación (1). En el código usamos esa **aproximación sencilla**, validada principalmente en el pasillo recto; no implementamos explícitamente el factor $\cos(e_\theta)$.

En nuestras primeras pruebas, al desplazar el robot cerca de 14.86 cm hacia la izquierda, el estimador dio cerca de −14.9 cm. Fue una comprobación útil de la convención y de la escala, aunque una sola coincidencia no demuestra precisión general.

---

## 4. Deducción del error angular

### 4.1. ¿Por qué no basta con medir izquierda y derecha?

Un robot podría estar centrado **en un instante** y, sin embargo, apuntar hacia una pared. Aunque $d_i\approx d_d$, si continúa avanzando con un ángulo no nulo terminará cambiando su posición lateral. Por eso necesitábamos estimar dos cantidades diferentes: **desplazamiento lateral** y **orientación**.

### 4.2. De mediciones polares a puntos de una pared

Cada rayo LiDAR proporciona una longitud $r_k$ y una dirección $\theta_k$. Considerando al sensor como origen local, sus extremos en coordenadas cartesianas son:

$$
\boxed{P_k=(x_k,y_k)=(r_k\cos\theta_k,\;r_k\sin\theta_k).}\qquad\text{(3)}
$$

Aplicamos esta transformación a los rayos próximos a 60° y 120°. Si ambos alcanzan la pared izquierda, sus extremos $P_1$ y $P_2$ permiten estimar la dirección de esa recta. El vector entre ellos es:

$$
\vec u=P_2-P_1=(x_2-x_1,\;y_2-y_1).
$$

De ahí se obtiene el ángulo dirigido:

$$
\boxed{\alpha_0=\mathrm{atan2}(y_2-y_1,\;x_2-x_1).}\qquad\text{(4)}
$$

### 4.3. Normalización: una recta no tiene orientación única

Una pared sigue siendo la misma recta si miramos su vector director en sentido contrario. Por tanto, una estimación de 179° representa prácticamente la misma inclinación que −1°. En el programa normalizamos a un intervalo de longitud $\pi$:

$$
\boxed{\alpha=\left((\alpha_0+\tfrac\pi2)\bmod\pi\right)-\tfrac\pi2.}\qquad\text{(5)}
$$

Cuando el robot gira $+10^\circ$ hacia la izquierda, una pared paralela al pasillo se ve girada aproximadamente $-10^\circ$ en el marco del robot. Por eso definimos:

$$
\boxed{e_\theta=-\alpha.}\qquad\text{(6)}
$$

- $e_\theta>0$: robot orientado hacia la izquierda respecto al pasillo.
- $e_\theta<0$: robot orientado hacia la derecha.

Este resultado supone que el eje delantero del LiDAR está alineado con el del robot y que los rayos elegidos observan una pared realmente recta.

### 4.4. Contraste con datos reales de la simulación

![Rayos y lecturas para las dos orientaciones](imagenes/05_pruebas_orientacion.png)

En una prueba con el robot aproximadamente en $X=1.0\,\mathrm m$, centrado, obtuvimos:

| Configuración del robot | Media $r_{60}$ | Media $r_{120}$ | Inclinación inferida |
|---|---:|---:|---:|
| Yaw nominal 0° | 0.4571 m | 0.4648 m | En torno a 0° |
| Yaw nominal +10° | 0.4364 m | 0.5478 m | Aproximadamente +10.85° para el robot |


### 4.5. Un fenómeno que encontramos: el rayo frontal cambia de obstáculo

![Giro y cambio de intersección del rayo frontal](imagenes/06_rayo_frontal.png)

**Análisis de la figura.** Si el robot está girado hacia una pared, su rayo de 0° ya no tiene por qué alcanzar el fondo del corredor: puede intersectar antes una pared lateral. La distancia frontal medida depende tanto de la posición del robot como del obstáculo alcanzado por el rayo.

En una prueba combinada, al iniciar girado hacia la pared, la distancia frontal mostrada fue **1.691 m**. Tras corregir el rumbo pasó a **2.016 m**, aunque el robot estaba avanzando. No significa necesariamente que retrocediera: es compatible con que el rayo comenzara a intersectar otra superficie más lejana. Por ello, una lectura frontal aislada debe interpretarse junto con la orientación y la geometría del entorno.

---

## 5. Geometría de seguridad y espacio lateral

### 5.1. ¿Por qué definimos una envolvente?

Durante el análisis surgió una dificultad: **estar cerca de una pared no significa necesariamente que el centro del robot haya llegado a ella**. El robot tiene un tamaño físico, y un giro o una corrección puede hacer que sus extremos se acerquen más a los obstáculos.

Para establecer una prueba conservadora decidimos aproximar el robot mediante una circunferencia de radio:

$$
R=0.15\,\mathrm m.
$$

No se dedujo este valor de una medición certificada del modelo: fue una **elección de diseño prudente** que queríamos ensayar antes de considerar radios menores. Añadimos una separación adicional:

$$
\varepsilon=0.05\,\mathrm m.
$$

![Robot quieto, radio, ancho y reserva lateral](imagenes/07_seguridad_lateral.png)

**Interpretación del esquema:** el círculo azul representa la envolvente supuesta de radio $R$; la línea naranja discontinua añade el margen $\varepsilon$. Si el robot se desplaza hacia una pared, disminuye la holgura disponible en ese lado. El diagrama es una representación geométrica idealizada, no una medición certificada de todas las piezas del TurtleBot3.

### 5.2. Deducción del espacio necesario

Si el robot está centrado, el espacio desde su centro hasta cualquiera de las paredes es $M/2$. Para alojar una envolvente de radio $R$ y conservar una reserva $\varepsilon$, necesitamos:

$$
\frac M2\geq R+\varepsilon
\quad\Longleftrightarrow\quad
\boxed{M\geq2(R+\varepsilon).}\qquad\text{(7)}
$$

Con nuestros valores:

$$
2(R+\varepsilon)=2(0.15+0.05)=0.40\,\mathrm m < M=0.80\,\mathrm m.
$$

Por tanto, el corredor elegido era suficientemente ancho para esta aproximación cuando el robot estaba centrado.

Si el robot está desplazado una cantidad $|e_y|$, su distancia perpendicular a la pared más cercana se reduce a:

$$
 d_{\min,\mathrm{ideal}}=\frac M2-|e_y|.
$$

La **holgura geométrica adicional** tras reservar la envolvente y el margen es:

$$
\boxed{h=\frac M2-|e_y|-(R+\varepsilon).}\qquad\text{(8)}
$$

Para un robot desplazado 15 cm:

$$
 h=0.40-0.15-(0.15+0.05)=0.05\,\mathrm m.
$$

A 20 cm del centro:

$$
 h=0.40-0.20-0.20=0.
$$

Esto explica el comportamiento observado cuando probamos posiciones iniciales cercanas a $Y=\pm0.20\,\mathrm m$: una variación de la lectura puede hacer que la distancia lateral alcance el umbral de parada. **No equivale a demostrar una colisión; significa que se agotó el margen conservador que definimos.**


### 5.3. Consecuencia para el control

Queremos garantizar una holgura mínima , esto es:
$$h\geq \epsilon$$
Como 
$$ h= d_{lateral}-R$$
entonces
$$ d_{lateral}-R \geq \epsilon$$

El programa utiliza:

$$
\boxed{d_{\mathrm{lateral,min}}=R+\varepsilon}
$$

Si la menor distancia lateral reciente cae por debajo de ese umbral, se ordena detenerse. Pero todavía lo supera y esta lo suficientemente cerca , reduce la velocidad lineal . Son reglas de seguridad **experimentales**, no un análisis exhaustivo de colisiones en cualquier orientación o intersección.

---

## 6. Caracterización del frenado

### 6.1. Pregunta que motivó el experimento

Antes de fijar un umbral frontal definitivo quisimos responder: **¿cuánto tarda el robot simulado en detenerse después de publicar velocidad cero y cuánto avanza durante ese intervalo?** No bastaba con dar por hecho que detener la publicación de velocidad significaba parar físicamente.

La velocidad inicial seleccionada para estas pruebas fue $v_c=0.05\,\mathrm{m/s}$, mucho menor que la propuesta inicial de 2 m/s, para no introducir riesgos innecesarios mientras todavía estábamos caracterizando la simulación.

### 6.2. Diseño de la prueba

![Modelo geométrico del recorrido durante el frenado](imagenes/09_modelo_frenado.png)

**Interpretación de la figura:** es un modelo ideal de velocidad frente al tiempo. El área naranja aproxima el recorrido durante la reacción, mientras el área verde aproxima el recorrido durante el frenado, bajo una desaceleración ideal lineal. La figura no es una curva de velocidad medida en una corrida real.

La prueba inicial se hizo con un umbral frontal cercano a **0.80 m** como condición de caracterización. No debe confundirse con la regla geométrica definitiva $M/2$ de la sección 1.

El ensayo consistió en mover el robot hacia la pared, registrar la velocidad de odometría antes y después de enviar el comando cero, y comparar el desplazamiento observado durante el frenado.

### 6.3. Modelo de tiempo de reacción y recorrido

Distinguimos tres cantidades:

- $t_r$: demora entre detectar la condición y comenzar a aplicar efectivamente la detención.
- $t_f$: intervalo empleado en reducir la velocidad de $v_c$ a cero.
- $\delta$: reserva adicional por incertidumbre de medición y actualización.

Si durante $t_f$ la desaceleración fuese aproximadamente uniforme, la velocidad media sería $v_c/2$. Entonces:

$$
 d_{\mathrm{reac}}\approx v_c t_r,\qquad
 d_{\mathrm{fren}}\approx\frac{v_c t_f}{2}.
$$

Con la reserva $\delta$, la separación necesaria antes de la pared sería:

$$
\boxed{d_{\mathrm{reserva}}>v_c t_r+\frac{v_c t_f}{2}+\delta.}\qquad\text{(9)}
$$

Esta ecuación es un **modelo simplificado para razonar sobre márgenes**. No supusimos que la desaceleración real de Gazebo fuera exactamente constante; por eso realizamos mediciones.

### 6.4. Resultados observados

| Repetición | Tiempo hasta velocidad menor que 0.005 m/s | Desplazamiento posterior | Distancia frontal final |
|---|---:|---:|---:|
| A | 0.0291 s | 0.0008 m | 0.8029 m |
| B | 0.0353 s | 0.0007 m | 0.7755 m |
| C | 0.0300 s | 0.0008 m | 0.7770 m |

En estas corridas el robot simulado se detuvo muy rápidamente. Los resultados respaldan que, **a 0.05 m/s y en ese escenario**, el recorrido posterior a la orden fue pequeño. Sin embargo, las cifras también dependen del muestreo de odometría, la sincronización del reloj y la frecuencia con que se reciben las velocidades. No extrapolamos esos milímetros a velocidades superiores ni a un robot físico.

**Conclusión experimental:** conservar un margen de seguridad aun cuando el frenado medido sea casi instantáneo. La prueba de frenado justifica la necesidad de medir; no elimina la necesidad de una reserva frontal.

---

## 7. Distancia frontal y ubicación del LiDAR

### 7.1. La distancia que mide el sensor no es necesariamente la distancia del centro

![Centro del robot y origen longitudinal del LiDAR](imagenes/10_offset_sensor.png)

*El dibujo exagera intencionadamente el desplazamiento del sensor para que se distinga la diferencia entre distancias. No está a escala en la coordenada $x_s$.*

Tomamos como referencia el eje $+X$ del robot y definimos $x_s$ como la posición longitudinal del origen del LiDAR respecto al centro de referencia. Si el LiDAR está detrás de ese centro, $x_s<0$ y, cuando el robot apunta directamente a una pared frontal plana, el LiDAR mide una distancia mayor:

$$
 d_{\mathrm{LiDAR}}=d_{\mathrm{centro}}-x_s.
$$

Por tanto:

$$
\boxed{d_{\mathrm{centro}}=d_{\mathrm{LiDAR}}+x_s.}\qquad\text{(10)}
$$

### 7.2. Estimación del desplazamiento a partir de nuestra prueba

En una captura de Gazebo, la posición del robot fue aproximadamente $X=2.24846\,\mathrm m$. Como la cara interna de la pared del fondo estaba en $X\approx3.0\,\mathrm m$, su distancia geométrica longitudinal resultaba:

$$
 d_{\mathrm{centro}}\approx3.0-2.24846=0.75154\,\mathrm m.
$$

En la misma situación obtuvimos una mediana frontal cercana a **0.7864 m**. Sustituyendo en la ecuación (10):

$$
 x_s\approx0.75154-0.7864=-0.03486\,\mathrm m.
$$

Redondeamos a una calibración **provisional**:

$$
\boxed{x_s=\mathrm{OFFSET\_LIDAR\_X}\approx-0.035\,\mathrm m.}
$$

Esto no demuestra la ubicación mecánica exacta del sensor. Es una estimación derivada de nuestras lecturas, válida bajo las hipótesis de pared frontal plana, robot casi alineado y referencia longitudinal coherente.

### 7.3. Deducción del umbral de parada usado en el programa

La meta geométrica de la sección 1 es detener el centro a $M/2$. Elegimos un **margen frontal** $\delta_f=0.060\,\mathrm m$, con lo cual la separación de seguridad que deseamos al detenernos se convierte en:

$$
 d_{\mathrm{centro,parada}}\approx\frac M2+\delta_f.
$$

Usando (10), la lectura umbral del sensor debe ser:

$$
\boxed{d_{\mathrm{LiDAR,umbral}}=\frac M2+\delta_f-x_s.}\qquad\text{(11)}
$$

Sustituyendo:

$$
 d_{\mathrm{LiDAR,umbral}}=0.40+0.060-(-0.035)=\boxed{0.495\,\mathrm m}.
$$

El controlador ordena parar cuando la **mediana temporal frontal** alcanza ese umbral. Se mantiene además una barrera frontal de emergencia basada en el dato reciente, más próxima a la pared. La distancia finalmente observada puede diferir del umbral por filtrado, frecuencia de control y frenado.

### 7.4. Por qué no conviene usar una sola lectura de 0°

Volvemos a la figura del rayo frontal girado de la sección 4.5. Mientras el robot se reorienta, el haz puede pasar de observar una pared lateral a observar la frontal. Por eso utilizamos **cinco rayos frontales vecinos**, su mediana espacial y una mediana temporal: queríamos que pequeñas fluctuaciones o un rayo aislado no dominaran la decisión de avance.

---

## 8. Deducción de la ley de control

### 8.1. Primera idea: corregir posición y orientación

![Efectos separados del error lateral y angular](imagenes/11_control_proporcional.png)

Nuestra propuesta inicial fue combinar el error lateral y el angular con una ley proporcional:

$$
\boxed{\omega=K_y e_y-K_\theta e_\theta.}\qquad\text{(12)}
$$

La señal del término lateral debe producir un giro **hacia el centro**, mientras el término angular debe contrarrestar la inclinación existente. Con nuestra convención, un robot a la derecha tiene $e_y>0$ y necesita, en principio, un giro positivo (hacia la izquierda). Si ya apunta demasiado a la izquierda, el término $-K_\theta e_\theta$ compensa ese exceso.

### 8.2. ¿Por qué limitamos $\omega$?

Si se incrementa demasiado $K_y$, una pequeña desviación lateral produce una orden de giro grande. Si se incrementa excesivamente la respuesta angular, pueden aparecer correcciones abruptas, sobrepasos y oscilaciones. No queríamos que el robot pudiera exigir velocidades de giro arbitrarias dentro de un corredor estrecho.

Por tanto se adoptó:

$$
\boxed{\omega=\mathrm{sat}(\omega,-0.30,0.30)\ \mathrm{rad/s}.}\qquad\text{(13)}
$$

La función $\mathrm{sat}(z,a,b)=\max(a,\min(z,b))$ mantiene la señal dentro de un intervalo. Este límite modera la maniobra, **pero no garantiza por sí solo que nunca haya una colisión**: también se necesitan comprobaciones de distancia lateral, orientación y velocidad.

### 8.3. Mejora del controlador: establecer primero la orientación deseada

Una de las mejoras más importantes que introdujimos en el controlador de la fase 1 fue dejar de corregir el desplazamiento lateral mediante una orden directa de giro y comenzar a establecer primero **hacia dónde debía apuntar el robot**.

La idea fundamental es que, para regresar al centro del pasillo, el robot necesita orientarse hacia él, pero no debe girar demasiado, porque podría acercarse peligrosamente a una pared o sobrepasar el centro.

#### 8.3.1. Problema del controlador anterior

Inicialmente utilizábamos la siguiente ley de control:

$$
\boxed{\omega=K_y e_y-K_\theta e_\theta}
$$

Donde:

| Variable | Significado |
|---|---|
| $e_y$ | Error lateral: qué tan desplazado está el robot del centro del pasillo. |
| $e_\theta$ | Error angular: qué tan girado está respecto al pasillo. |
| $K_y$ | Ganancia de corrección lateral. |
| $K_\theta$ | Ganancia de corrección angular. |
| $\omega$ | Velocidad angular ordenada al robot. |

Esta ecuación combina dos objetivos:

**Primer objetivo: corregir el desplazamiento lateral.**

El término $K_y e_y$ hace que el robot gire hacia el centro del pasillo.

**Segundo objetivo: corregir la orientación.**

El término $-K_\theta e_\theta$ intenta que el robot vuelva a quedar paralelo a las paredes.

El problema aparece cuando $e_y$ es grande. En ese caso, la contribución lateral puede provocar una orden de giro elevada.

Aunque limitábamos la velocidad angular a $\pm 0.30\ \mathrm{rad/s}$, **no habíamos establecido explícitamente cuánto podía inclinarse el robot respecto al pasillo**.

Aquí encontramos una diferencia fundamental: **limitar la rapidez del giro no es lo mismo que limitar el ángulo que queremos alcanzar**.

#### 8.3.2. Identificación de una orientación deseada

Partimos de la ecuación original, antes de aplicar la saturación:

$$
\omega=K_y e_y-K_\theta e_\theta
$$

Factorizamos $K_\theta$:

$$
\omega
=
K_\theta
\left(
\frac{K_y}{K_\theta}e_y-e_\theta
\right)
$$

Observamos que la expresión dentro del paréntesis representa la diferencia entre dos orientaciones:

$$
\underbrace{\frac{K_y}{K_\theta}e_y}_{\text{Orientación deseada}}
-
\underbrace{e_\theta}_{\text{Orientación actual}}
$$

Esto tiene la estructura de un controlador proporcional de orientación:

$$
\omega=K_\theta(\theta_{\mathrm{obj}}-e_\theta)
$$

Por tanto, identificamos una orientación deseada sin restricciones:

$$
\boxed{
\theta_{\mathrm{obj,libre}}
=
\frac{K_y}{K_\theta}e_y
}
$$

Esta expresión significa que **la orientación deseada depende de cuánto se encuentre desplazado el robot respecto al centro del pasillo**.

Cuanto mayor sea el error lateral, mayor será el ángulo que el controlador propone para acercarse al centro.

Sin embargo, encontramos un problema: para desplazamientos laterales grandes, el ángulo deseado también podía ser demasiado grande.

#### 8.3.3. Limitación de la orientación deseada

Supongamos que el robot se encuentra bastante desplazado hacia la derecha del pasillo.

El controlador necesita orientarlo hacia la izquierda para comenzar a corregir su posición. Sin embargo, no queremos que intente alcanzar una inclinación excesiva.

Por eso introdujimos una función de saturación que limita el ángulo deseado a $\pm 10^\circ$:

$$
\boxed{
\theta_{\mathrm{obj}}
=
\mathrm{sat}
\left(
\frac{K_y}{K_\theta}e_y,
-10^\circ,
+10^\circ
\right)
}
$$

La función de saturación se define como:

$$
\mathrm{sat}(x,a,b)=
\begin{cases}
a, & x<a,\\
x, & a\leq x\leq b,\\
b, & x>b.
\end{cases}
$$

En nuestro caso:

- Si el ángulo calculado supera $+10^\circ$, utilizamos $+10^\circ$.
- Si el ángulo calculado es inferior a $-10^\circ$, utilizamos $-10^\circ$.
- Si el ángulo calculado se encuentra entre esos límites, conservamos su valor.

Esto no significa que el robot nunca pueda superar los $10^\circ$, sino que **el controlador no solicita deliberadamente una orientación superior a ese límite para corregir el desplazamiento lateral**.

#### 8.3.4. ¿Qué sucede mientras el robot se acerca al centro?

Consideremos un robot que inicialmente está desplazado hacia la derecha del pasillo.

El comportamiento esperado se divide en tres momentos.

**Momento 1. Robot muy desplazado**

El error lateral es grande. Por tanto, el controlador solicita una orientación moderada hacia el centro, con una inclinación máxima de $10^\circ$.

El robot comienza a avanzar en una dirección que le permite reducir su desplazamiento lateral.

**Momento 2. Robot acercándose al centro**

A medida que el robot avanza, el error lateral disminuye.

Como la orientación deseada depende de $e_y$, también comienza a disminuir el ángulo que el controlador solicita.

Por tanto, **el robot empieza a enderezarse mientras todavía se está acercando al centro**.

**Momento 3. Robot prácticamente centrado**

Cuando el error lateral se aproxima a cero:

$$
e_y\approx 0
$$

La orientación deseada también se aproxima a cero:

$$
\theta_{\mathrm{obj}}\approx 0
$$

En consecuencia, el controlador busca que el robot vuelva a quedar paralelo a las paredes del pasillo.

Esta fue precisamente la mejora: **no esperamos hasta que el robot alcance el centro para comenzar a corregir su orientación**.

La corrección angular comienza progresivamente conforme disminuye el desplazamiento lateral.

#### 8.3.5. Cálculo de la velocidad angular

Una vez establecida la orientación deseada, necesitamos determinar qué velocidad angular debe utilizar el robot para alcanzarla.

Para ello, comparamos la orientación deseada con la orientación actual:

$$
e_{\mathrm{rumbo}}=\theta_{\mathrm{obj}}-e_\theta
$$

Después aplicamos un controlador proporcional:

$$
\omega=K_\theta e_{\mathrm{rumbo}}
$$

Finalmente, limitamos la velocidad angular a $\pm 0.30\ \mathrm{rad/s}$:

$$
\boxed{
\omega=
\mathrm{sat}
\left(
K_\theta(\theta_{\mathrm{obj}}-e_\theta),
-0.30,
+0.30
\right)
}
$$

Esta ecuación permite establecer tres situaciones:

- **El robot todavía no apunta suficientemente hacia el centro:** se ordena girar en la dirección necesaria.
- **El robot alcanzó aproximadamente la orientación deseada:** la velocidad angular se aproxima a cero.
- **El robot se inclinó más de lo necesario:** el controlador ordena corregir en sentido contrario.

Por tanto, el controlador establece primero hacia dónde debe apuntar el robot y después calcula qué tan rápido debe girar para aproximarse a esa orientación.

#### 8.3.6. Diferencia entre las dos saturaciones

Es importante distinguir los dos límites que introdujimos en el controlador:

| Saturación | Magnitud limitada | Objetivo |
|---|---|---|
| $\theta_{\mathrm{obj}}\in[-10^\circ,10^\circ]$ | Orientación deseada | Evitar que el controlador solicite inclinaciones excesivas durante la corrección lateral. |
| $\omega\in[-0.30,0.30]\ \mathrm{rad/s}$ | Velocidad angular | Limitar la rapidez con la que gira el robot. |

La primera saturación establece **cuánto queremos que se incline el robot**, mientras que la segunda establece **qué tan rápido puede girar para alcanzar esa inclinación**.

Estos límites no garantizan por sí solos que el robot evite las paredes. Por ello, mantenemos las comprobaciones de distancia lateral y las condiciones de parada de seguridad.

#### 8.3.7. ¿Cuál fue la mejora introducida?

Antes, el controlador combinaba directamente el error lateral y el error angular para calcular una velocidad de giro.

Después de la modificación, establecimos dos decisiones:

1. **Calcular la orientación deseada:** determinar hacia dónde debe apuntar el robot para disminuir su desplazamiento lateral, limitando esa orientación a $\pm 10^\circ$.
2. **Calcular la velocidad angular:** comparar la orientación deseada con la actual y ordenar el giro necesario, respetando el límite de $\pm 0.30\ \mathrm{rad/s}$.

La mejora consistió en **interpretar el error lateral como una orientación deseada que cambia progresivamente durante el desplazamiento**.

Cuando el robot está lejos del centro, apunta moderadamente hacia él. Conforme se acerca, disminuye esa inclinación y, al llegar al centro, busca recuperar su orientación paralela a las paredes.

Finalmente, es importante señalar que la expresión

$$
\theta_{\mathrm{obj,libre}}=\frac{K_y}{K_\theta}e_y
$$

surge de una **reescritura algebraica de nuestra ley de control original**.

La verdadera modificación del comportamiento aparece cuando limitamos explícitamente ese ángulo antes de calcular la velocidad angular.

De esta manera, conseguimos una estrategia de corrección progresiva que distingue entre **hacia dónde debe dirigirse el robot** y **cómo debe ajustar su orientación para alcanzar ese rumbo**.


### 8.4. Interpretación mediante la trayectoria conceptual

![Trayectoria conceptual de recentrado compartida durante el análisis](imagenes/13_recentrado_progresivo.png)

**Qué representa esta figura y cómo se relaciona con (14)–(15):**

- **Inicio:** existe un error lateral y se selecciona un rumbo objetivo hacia el centro.
- **Corrección:** el robot avanza mientras la componente lateral de su movimiento reduce el desplazamiento.
- **Enderezamiento:** al disminuir $|e_y|$, también disminuye $|\theta_{\mathrm{obj}}|$; el controlador deja de solicitar una inclinación tan grande.
- **Centro:** cuando los errores quedan dentro de las tolerancias, deja de haber necesidad de seguir corrigiendo.

El dibujo muestra una **trayectoria conceptual**, no las coordenadas exactas de una corrida de Gazebo. Las medidas reales se analizan con los registros en la sección 10.


---

## 9. Filtros, tolerancias y condiciones de parada

### 9.1. Histéresis: evitar correcciones por ruido

Las lecturas del LiDAR fluctúan aun con el robot quieto. Si se activara y desactivara la corrección con un único umbral, el controlador podría estar cambiando de estado continuamente. Por ello establecimos **dos niveles de tolerancia**:

| Decisión | Error lateral | Error angular |
|---|---:|---:|
| Activar corrección cuando **alguno** supera | 0.015 m | 2° |
| Desactivar corrección cuando **ambos** están por debajo de | 0.005 m | 0.5° |

Esta lógica se conoce como *histéresis*. Mientras el robot está dentro de la banda de tolerancia desactivada, se publica $\omega=0$ para no perseguir fluctuaciones sin importancia práctica.

### 9.2. Reglas de supervisión

Además de las ecuaciones de centrado, el programa incluye comprobaciones independientes:

### 9.2. Reglas de supervisión y seguridad

Además de calcular las correcciones de posición y orientación, el controlador supervisa continuamente las distancias a las paredes, la disponibilidad de los sensores y el tiempo de navegación.

Estas comprobaciones permiten reducir la velocidad o detener el robot cuando se presentan condiciones que comprometen la seguridad del movimiento.

| Condición supervisada | Límite establecido | Acción del controlador |
|---|---|---|
| Proximidad excesiva a una pared lateral | Distancia lateral ≤ 0.20 m | Detener el robot. |
| Proximidad moderada a una pared lateral | 0.20 m < distancia lateral < 0.27 m | Reducir la velocidad lineal a 0.025 m/s. |
| Desviación angular excesiva | Pendiente de verificar en el código | Aplicar la condición de seguridad angular implementada. |
| Distancia de parada ante la pared frontal | Distancia frontal filtrada ≤ 0.495 m | Detenerse al alcanzar el objetivo. |
| Proximidad frontal de emergencia | Lectura frontal inferior a la barrera de emergencia | Detenerse inmediatamente. |
| Pérdida de información de sensores | Datos del LiDAR u odometría sin actualizar | Detenerse por seguridad. |
| Tiempo máximo de navegación | Tiempo de avance superior al permitido | Detenerse. |

**Observación:** las reglas de parada tienen prioridad sobre las órdenes normales de movimiento. Los límites establecidos corresponden a la configuración experimental de la fase 1 y no constituyen una garantía absoluta de ausencia de colisiones.

### 9.3. Cadena de decisiones

![Secuencia de percepción, seguridad y control](imagenes/15_diagrama_control.png)

El ciclo de decisión quedó organizado de la siguiente forma:

1. Comprobar que las lecturas del LiDAR y la odometría son recientes y válidas.
2. Calcular distancias laterales, distancia frontal y orientación de la pared.
3. Obtener las medianas espaciales y temporales de las variables relevantes.
4. **Verificar primero** las barreras de seguridad; si se cumple una condición de detención, no calcular ni enviar un avance nuevo.
5. Evaluar la histéresis y calcular el rumbo objetivo acotado.
6. Calcular la velocidad angular limitada y elegir velocidad lineal nominal o precautoria.
7. Repetir el proceso hasta la parada frontal o hasta una condición de interrupción.

![Estados de corrección y tolerancias](imagenes/14_histeresis.png)

Este último esquema explica por qué se utilizaron **dos bandas diferentes**: una para comenzar a corregir y otra más estricta para considerar terminada la corrección. Es una decisión de control tomada tras observar fluctuaciones del sensor, no una identidad matemática del modelo geométrico.

---

## 10. Experimentos de validación

### 10.1. Protocolo empleado

Después de caracterizar los sensores y el frenado, se colocó el robot en diferentes posiciones iniciales del mismo corredor. Se mantuvo aproximadamente $X=1.0\,\mathrm m$ y se variaron $Y$ y la orientación en Gazebo. Se contrastaron los errores estimados, el rumbo solicitado, las velocidades y la distancia frontal con la evolución geométrica esperada.

### 10.2. Matriz corregida de escenarios

**Los signos de $e_y$ se consignan con la convención de la sección 3, no con el signo de $Y$ global.** Las observaciones se basan en los ensayos efectuados y en las posiciones finales registradas; no representan tasas de éxito estimadas estadísticamente.

| Caso | $Y$ inicial | Yaw inicial | $e_y$ esperado | Observación |
|---|---:|---:|---:|---|
| Base | 0 m | 0° | 0 | Avance recto y parada |
| Lateral izquierda | +0.10 m | 0° | Negativo | Recentrado y parada |
| Lateral derecha | −0.10 m | 0° | Positivo | Recentrado y parada |
| Lateral izquierda mayor | +0.15 m | 0° | Negativo | Recentrado con rumbo limitado |
| Lateral derecha mayor | −0.15 m | 0° | Positivo | Recentrado con rumbo limitado |
| Angular izquierda | 0 m | +10° | ≈0 | Corrección angular y parada |
| Angular derecha | 0 m | −10° | ≈0 | Corrección angular y parada |
| Combinado izquierda | +0.10 m | +10° | Negativo | Corrige posición y rumbo |
| Combinado derecha | −0.10 m | −10° | Positivo | Corrige posición y rumbo |

La tabla agrupa **nueve condiciones iniciales ensayadas**; no debe convertirse en una tasa de confiabilidad. Para evaluar repetibilidad sería necesario repetir cada condición muchas veces y conservar las medidas sincronizadas de todas las ejecuciones.

### 10.3. Casos con desplazamiento lateral y orientación inicialmente nula

Con $Y=+0.10\,\mathrm m$, el robot se encontraba a la izquierda del centro y su $e_y$ estimado fue negativo. El controlador pidió inicialmente un ángulo negativo, de manera que el robot apuntara hacia la derecha del pasillo. La magnitud de $e_y$ disminuyó progresivamente y el robot terminó próximo al eje central.

Con $Y=-0.10\,\mathrm m$ ocurrió el caso simétrico. Las pruebas de desplazamientos iniciales de 15 cm fueron especialmente útiles para comprobar que la orientación objetivo quedaba acotada a 10° y que el robot podía regresar al centro sin depender de una maniobra angular indefinida.

### 10.4. Casos con error angular puro

En los experimentos con $Y\approx0$ y yaw inicial $\pm10^\circ$, el robot corrigió su orientación y continuó avanzando prácticamente paralelo a las paredes. Por ejemplo, en el caso de yaw inicial **−10°**, el registro comenzó con $e_\theta\approx-9.41^\circ$, alcanzó aproximadamente $-4.24^\circ$ al segundo siguiente y luego se aproximó a cero.

### 10.5. Prueba combinada: robot a la derecha, orientado hacia su pared derecha

Se colocó el robot aproximadamente en $X=1.0$ m, $Y=-0.10$ m y yaw $-10^\circ$. En esta configuración, el robot estaba **a la derecha** del pasillo y su eje longitudinal apuntaba más hacia esa misma pared. Fue una prueba relevante porque un único error no describía adecuadamente la situación: había que corregir **posición y rumbo simultáneamente**.

Los valores de la primera muestra filtrada fueron $e_y=+0.090$ m y $e_\theta=-9.96^\circ$. La ley de rumbo objetivo llevó $\theta_{obj}$ a $+10^\circ$, indicando un giro a la izquierda. La diferencia de orientación deseada equivalió a aproximadamente $19.96^\circ=0.348$ rad, y con $K_\theta=1\,\mathrm{s}^{-1}$ la velocidad angular proporcional libre habría sido $+0.348$ rad/s. Por tanto, intervino el límite:

$$
oxed{\omega=\min(0.348,0.30)=+0.30\ \mathrm{rad/s}.}
$$

**Resultados seleccionados de la ejecución registrada:**

| Tiempo relativo aproximado | $e_y$ (m) | $e_\theta$ (°) | $\theta_{obj}$ (°) | Frontal filtrado (m) |
|---:|---:|---:|---:|---:|
| 0 s | +0.090 | −9.96 | +10.00 | 1.691 |
| 2 s | +0.105 | +10.98 | +10.00 | 1.996 |
| 6 s | +0.067 | +8.38 | +7.68 | 1.790 |
| 10 s | +0.040 | +4.61 | +4.63 | 1.565 |
| 20 s | +0.015 | +2.11 | +1.67 | 1.040 |
| 30 s | +0.003 | −0.42 | 0.00 | 0.534 |

![Evolución real de los errores en el caso combinado derecho](imagenes/16_resultados_caso_derecha.png)

**Interpretación geométrica:** al comienzo, mientras el robot reorientaba su eje, el error lateral todavía podía aumentar ligeramente. Después de alcanzar una orientación favorable al centro, el error lateral disminuyó progresivamente de unos **9.0 cm a 0.3 cm**. Al acercarse al eje, el objetivo angular también se redujo hasta cero, evitando continuar curvando la trayectoria.

![Distancia frontal observada durante la maniobra](imagenes/18_distancia_frontal.png)

**Fenómeno a destacar:** la distancia frontal pasó aproximadamente de 1.691 a 2.016 m cuando el robot giró. Esto no significa que retrocediera: el rayo frontal pudo pasar de alcanzar una pared lateral a alcanzar la pared del fondo. Este fenómeno fue coherente con el análisis geométrico previo de la sección 4.5.

La ejecución terminó con **detención por distancia frontal objetivo con margen**. Ese resultado es evidencia de éxito funcional en el escenario ensayado; no constituye una cota estadística general de precisión.

### 10.6. Prueba combinada simétrica: robot a la izquierda, orientado hacia su pared izquierda

Para este caso se colocó el robot en $Y=+0.10$ m y yaw $+10^\circ$. El error lateral inicial fue $e_y\approx-0.096$ m y el angular $e_\theta\approx+8.34^\circ$. Como se requería volver hacia el centro desde la izquierda, se pidió un rumbo objetivo de $-10^\circ$; la velocidad angular inicial alcanzó el límite $-0.30$ rad/s.

| Etapa | $e_y$ (m) | $e_\theta$ (°) | Interpretación |
|---|---:|---:|---|
| Inicial | −0.096 | +8.34 | Desplazado a la izquierda y orientado hacia esa pared |
| Tras unos 2 s | −0.103 | −10.10 | Ha girado hacia la derecha; comienza la fase de recentrado |
| Tras unos 10 s | −0.036 | −4.91 | Se ha reducido notablemente el error lateral |
| Hacia 20 s | −0.013 | −1.00 | Se aproxima al eje y reduce su inclinación |
| Última muestra previa a parar | −0.003 | +0.28 | Posición cercana al eje y orientación casi paralela |

![Evolución real del caso combinado simétrico](imagenes/17_resultados_caso_izquierda.png)

**Conclusión comparativa:** los dos casos combinados presentaron una respuesta compatible con nuestra regla de signos. En uno se solicitó inicialmente giro positivo y en el otro giro negativo; en ambos, los errores terminaron próximos a cero y se alcanzó la condición de parada frontal. La similitud es cualitativa, no prueba identidad dinámica perfecta.

### 10.7. Precaución: odometría acumulada frente a pose de Gazebo

En algunas pruebas el log de odometría mostró coordenadas como $x=15.884$, mientras el panel de Gazebo mostraba una posición del modelo cercana a $X=2.56\,\mathrm m$. Como se reposicionó el robot entre ensayos, **no se deben comparar directamente esos valores sin comprobar el origen y la transformación de los marcos de referencia**. En esta fase la verificación principal del recentrado provino de las lecturas locales y la pose visual de Gazebo; la discrepancia debe investigarse antes de usar odometría acumulada para navegación global o DFS.

---
## 11. Problemas encontrados y decisiones tomadas

Durante el desarrollo de la fase 1 identificamos dificultades relacionadas con la simulación, las mediciones del LiDAR, la corrección de la trayectoria y las condiciones de seguridad. A continuación se presentan los principales problemas y las decisiones adoptadas.

| Problema identificado | Causa o evidencia observada | Solución implementada |
|---|---|---|
| Gazebo no encontraba los modelos del TurtleBot3. | Aparecían errores como `model://turtlebot3_common/... could not be resolved`. | Configurar `GZ_SIM_RESOURCE_PATH` con la ubicación de los modelos antes de iniciar Gazebo. |
| Las mediciones del LiDAR variaban incluso con el robot detenido. | Se registraban pequeñas diferencias entre barridos consecutivos, del orden de milímetros o centímetros. | Aplicar la mediana a las lecturas de sectores y utilizar una ventana de los últimos cinco barridos para reducir las variaciones. |
| La distancia frontal podía aumentar mientras el robot avanzaba. | Al corregir su orientación, el rayo frontal podía alcanzar una superficie diferente. | Interpretar la distancia frontal considerando también la geometría del entorno y la orientación del robot. |
| El robot podía girar excesivamente al corregir desplazamientos laterales grandes. | La ley inicial no limitaba explícitamente el ángulo deseado, lo que podía provocar una parada por orientación. | Introducir una orientación objetivo $\theta_{\mathrm{obj}}$, limitada a $\pm 10^\circ$, antes de calcular la velocidad angular. |
| Riesgo de aproximarse demasiado a las paredes laterales. | El robot debía conservar una holgura mínima de 0.05 m respecto a su envolvente de seguridad. | Establecer una distancia lateral mínima de 0.20 m para detenerse y un umbral de precaución de 0.27 m para reducir la velocidad. |
| Diferencia entre la posición del LiDAR y el centro geométrico del robot. | Una comparación geométrica mostró una diferencia aproximada de 3.5 cm. | Considerar provisionalmente un desplazamiento longitudinal del sensor de $x_s=-0.035\,\mathrm{m}$. |
| Diferencias entre la odometría y la posición global mostrada por Gazebo. | Los reposicionamientos del robot y las diferencias entre sistemas de referencia podían producir coordenadas distintas. | Evitar interpretar directamente la odometría acumulada como una posición global absoluta verificada. |


Estas decisiones se tomaron durante la **Fase 1**; ninguna elimina la necesidad de validar de nuevo el sistema en pasillos de otro ancho, con obstáculos distintos y durante maniobras de giro.

---

## 12. Conclusiones y límites de la fase

![Resumen del procedimiento de la primera fase](imagenes/20_resumen_fase.png)

**Criterio de lectura de resultados:** las tablas recogen ensayos reportados en la simulación y las gráficas muestran las series periódicas disponibles de los dos casos combinados. Las ilustraciones del robot, los triángulos y las zonas de seguridad son esquemas interpretativos, no imágenes medidas por un sistema de captura de movimiento. Para evaluar precisión física harían falta repeticiones controladas, medición de verdad terreno y sincronización completa de pose y lecturas.

**Lo que sí pudimos verificar en el escenario de prueba:**

- El LiDAR permite estimar un desplazamiento lateral mediante diferencias de distancia y una orientación angular mediante dos rayos que observan la misma pared.
- El control con **rumbo objetivo limitado** permite regresar al centro en los casos ensayados, incluso con error lateral y angular simultáneos.
- La limitación de $\omega$, la reducción precautoria de $v$, la histéresis y las condiciones de parada contribuyen a hacer las pruebas más predecibles.
- La orden de detención frontal se activó en las ejecuciones registradas antes de que se observara un contacto con la pared del fondo.

**Lo que todavía no está demostrado:**

- Una cota general de error de posición y orientación para cualquier pasillo.
- La ausencia de colisiones en todos los ángulos posibles o durante giros en espacios reducidos.
- El comportamiento en bifurcaciones, intersecciones y pasillos sin paredes paralelas.
- La equivalencia exacta entre pose de Gazebo, odometría y coordenadas que usará el generador de laberintos.

Por tanto, se considera concluido **el ensayo funcional de avance y recentrado en un pasillo recto**. El siguiente bloque del proyecto deberá estudiar por separado la **verificación de espacio y el control del giro**. Solo después abordaremos detección de intersecciones y exploración DFS, manteniendo la misma metodología: idea → deducción → predicción → experimento → análisis.

---
### 13. Evidencia experimental del funcionamiento del controlador

### Demostración experimental: corrección del error lateral y angular

En el siguiente video se presenta una prueba del controlador de la fase 1, utilizando una configuración inicial con desplazamiento lateral y desviación angular respecto al pasillo.

[![Ver demostración de la fase 1](https://img.youtube.com/vi/_u9Dv-hpJ8M/hqdefault.jpg)](https://youtu.be/_u9Dv-hpJ8M)

**[Ver video de la demostración en YouTube](https://youtu.be/_u9Dv-hpJ8M)**

---
## 14. Anexo: ecuaciones y correspondencia con el código

### 14.1. Resumen de ecuaciones

| N.º | Ecuación | Aplicación |
|---|---|---|
| (1) | $e_y\approx\dfrac{d_i-d_d}{2}$ | Estimación del error lateral a partir del LiDAR. |
| (2) | $e_y=\dfrac{r_i-r_d}{2}\cos(e_\theta)$ | Corrección geométrica ideal, deducida pero no implementada. |
| (3) | $P_k=(r_k\cos\theta_k,\;r_k\sin\theta_k)$ | Conversión de mediciones polares del LiDAR a coordenadas cartesianas. |
| (4) | $\alpha_0=\mathrm{atan2}(\Delta y,\Delta x)$ | Cálculo de la dirección de una pared. |
| (5) | $\alpha=\mathrm{normalizar}_{\pi}(\alpha_0)$ | Normalización de la orientación de una pared módulo $\pi$. |
| (6) | $e_\theta=-\alpha$ | Estimación del error angular respecto al pasillo. |
| (7) | $M\geq 2(R+\varepsilon)$ | Condición geométrica conservadora para circular con holgura. |
| (8) | $h=\dfrac{M}{2}-\lvert e_y\rvert-R$ | Estimación de la holgura lateral mínima disponible. |
| (9) | $d_{\mathrm{reserva}}>vt_r+\dfrac{vt_f}{2}+\delta$ | Modelo simplificado de distancia de frenado. |
| (10) | $d_{\mathrm{centro}}=d_{\mathrm{LiDAR}}+x_s$ | Compensación del desplazamiento longitudinal del LiDAR. |
| (11) | $d_{\mathrm{LiDAR,umbral}}=\dfrac{M}{2}+\delta_f-x_s$ | Cálculo del umbral de parada frontal. |
| (12) | $\omega=K_y e_y-K_\theta e_\theta$ | Ley de control proporcional inicial. |
| (13) | $\omega=\mathrm{sat}(\omega_{\mathrm{sin\ sat}},-0.30,+0.30)$ | Limitación de la velocidad angular en rad/s. |
| (14) | $\theta_{\mathrm{obj}}=\mathrm{sat}\left(\dfrac{K_y}{K_\theta}e_y,-10^\circ,+10^\circ\right)$ | Cálculo de la orientación deseada con límite angular. |
| (15) | $\omega=\mathrm{sat}\left(K_\theta(\theta_{\mathrm{obj}}-e_\theta),-0.30,+0.30\right)$ | Ley de control angular mejorada, con salida en rad/s. |
| (16) | $\dot e_y\approx-v\sin(e_\theta)$ | Interpretación cinemática de la evolución del error lateral. |


### 14.2. Cambios efectuados en el controlador y razón de cada cambio


El propósito de esta sección es **registrar las decisiones de diseño y la evolución del controlador durante la fase 1**, sin reproducir el código ni sus mensajes de diagnóstico.

| Etapa del desarrollo | Modificación implementada | Justificación |
|---|---|---|
| Percepción inicial | Se sustituyeron las lecturas individuales por mediciones de los sectores frontal, izquierdo y derecho. | Las mediciones aisladas presentaban pequeñas variaciones, incluso cuando el robot permanecía detenido. |
| Estimación de orientación | Se incorporaron rayos próximos a 60° y 120°, utilizando sus ángulos reales del barrido LiDAR. | Estimar la orientación de las paredes y evitar errores asociados con la discretización angular del sensor. |
| Validación de mediciones | Se descartaron lecturas inválidas y se exigió un número suficiente de observaciones válidas. | Evitar que valores infinitos, ausentes o incorrectos afectaran las decisiones de movimiento. |
| Filtrado de datos | Se incorporaron medianas espaciales y un filtrado temporal basado en cinco barridos. | Disminuir la influencia del ruido y de mediciones anómalas sobre las correcciones del controlador. |
| Control inicial | Se implementó una ley proporcional que combina el error lateral $e_y$ y el error angular $e_\theta$. | Corregir simultáneamente el desplazamiento lateral y la orientación respecto al pasillo. |
| Seguridad angular | Se limitó la velocidad angular a $\lvert\omega\rvert\leq0.30\ \mathrm{rad/s}$. | Evitar órdenes de giro excesivamente rápidas durante las correcciones. |
| Seguridad lateral | Se estableció un radio conservador $R=0.15\ \mathrm{m}$, un margen adicional $\varepsilon=0.05\ \mathrm{m}$ y un umbral de precaución de 0.27 m. | Mantener una holgura de seguridad respecto a las paredes y reducir la velocidad cuando disminuyera el espacio disponible. |
| Frenado frontal | Se estableció una distancia de parada basada en $M/2$, la compensación longitudinal del LiDAR y un margen adicional. | Detener el robot antes de alcanzar la pared frontal, considerando las limitaciones del sistema. |
| Mejora del controlador | Se introdujo una orientación deseada $\theta_{\mathrm{obj}}$, limitada a $\pm10^\circ$, independiente del límite aplicado a $\omega$. | Evitar que desplazamientos laterales grandes produjeran orientaciones deseadas excesivas y permitir una recuperación progresiva del centrado. |
| Tolerancias de control | Se incorporó histéresis para activar y desactivar correcciones. | Reducir las oscilaciones provocadas por pequeñas variaciones de las mediciones cerca del centro. |
| Supervisión de seguridad | Se añadieron verificaciones de actualización de sensores, distancias de seguridad y condiciones de parada. | Evitar que el robot continuara desplazándose sin información confiable o cuando se alcanzaran los límites establecidos. |
