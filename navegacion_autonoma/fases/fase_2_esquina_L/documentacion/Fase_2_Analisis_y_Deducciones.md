# Fase 2 — Navegación autónoma en una esquina en L

**Proyecto:** navegación autónoma con TurtleBot3 Burger  
**Plataforma:** Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic  
**Objeto de estudio:** detectar una apertura a la izquierda, aproximarse al centro de giro, ejecutar una rotación de 90° y recuperar el centrado en el pasillo siguiente.  

> **Criterio de evidencia.** La revisión editorial y matemática de este archivo se basa en el documento y sus resultados citados; la correspondencia exacta de guardas y coordenadas con el código ejecutable debe cotejarse con la versión del repositorio usada en la simulación. Se distingue entre **deducción geométrica**, **dato observado en un ensayo**, **cálculo derivado**, **funcionalidad implementada** y **validación pendiente**. Los valores proceden de simulación; ninguna distancia o tolerancia constituye una garantía general de ausencia de colisiones.

## Índice

1. [Planteamiento y relación con la fase 1](#1-planteamiento-y-relación-con-la-fase-1)
2. [Geometría del escenario y convenciones](#2-geometría-del-escenario-y-convenciones)
3. [Percepción de una apertura lateral](#3-percepción-de-una-apertura-lateral)
4. [Deducción del ancho del nuevo pasillo](#4-deducción-del-ancho-del-nuevo-pasillo)
5. [Aproximación y parada antes del giro](#5-aproximación-y-parada-antes-del-giro)
6. [Comprobación geométrica del espacio](#6-comprobación-geométrica-del-espacio)
7. [Deducción y control del giro de 90 grados](#7-deducción-y-control-del-giro-de-90-grados)
8. [Recuperación del centrado en el pasillo nuevo](#8-recuperación-del-centrado-en-el-pasillo-nuevo)
9. [Integración: estados y supervisión](#9-integración-estados-y-supervisión)
10. [Problemas, decisiones y limitaciones](#10-problemas-decisiones-y-limitaciones)
11. [Conclusiones](#11-conclusiones)
12. [Anexo: resumen de ecuaciones y correspondencia con código](#12-anexo-resumen-de-ecuaciones-y-correspondencia-con-código)
13. [Resultados experimentales: tablas y gráficas](#13-resultados-experimentales-tablas-y-gráficas)

---



![Geometría del pasillo en L](imagenes/pasillo_en_L.png)

## 1. Planteamiento y relación con la fase 1

### 1.1. El nuevo problema

En la fase 1, el robot avanzaba entre dos paredes paralelas. Podía estimar el error lateral y angular y detenerse frente a una pared. En una **esquina en L** esa hipótesis deja de mantenerse durante todo el trayecto: termina la pared izquierda, aparece un nuevo pasillo perpendicular y el robot debe cambiar su dirección de avance.

Nuestro problema se dividió en cinco cuestiones:

1. ¿Cómo distinguir una abertura real de una medición anómala del LiDAR?
2. ¿Cómo estimar dónde comienza el nuevo pasillo y cuál es su ancho?
3. ¿Cómo detener el centro del robot en una posición adecuada para girar?
4. ¿Cómo efectuar el giro de 90° sin continuar trasladándose intencionalmente?
5. ¿Cómo volver al centro del pasillo nuevo aunque inicialmente falte una referencia lateral?

### 1.2. Método de trabajo

Se desarrollaron primero verificaciones de percepción **sin movimiento**, luego aproximaciones y giros **por separado**, más tarde ensayos de recuperación y finalmente un **integrador por estados**. Este orden permite identificar qué etapa falla sin confundir los errores de detección, desplazamiento, giro y recentrado.

En la ejecución integrada, las entradas del controlador son el LiDAR (`/scan`) y la odometría (`/odom`). La pose global del Inspector de Gazebo se utiliza para **evaluar** los ensayos, no para dirigir normalmente al robot.

## 2. Geometría del escenario y convenciones

### 2.1. Convenciones de signo

El LiDAR utiliza $0^\circ$ hacia delante, $90^\circ$ hacia la izquierda y $270^\circ$ hacia la derecha. Las rotaciones positivas son antihorarias. Conservamos la convención de la fase 1:

$$
\boxed{e_y=\frac{d_L-d_R}{2}.}
$$

Así, $e_y>0$ significa desplazamiento hacia la **derecha del pasillo**, y $e_y<0$ significa desplazamiento hacia la **izquierda**. Después de girar hacia +Y, la izquierda y derecha siguen siendo relativas al avance; no es necesario conservar la equivalencia particular $e_y\approx-Y$ del primer pasillo.

### 2.2. Envolvente conservadora del robot

Adoptamos radio conservador $R=0.15\,\mathrm m$ y margen $\varepsilon=0.05\,\mathrm m$:

$$
\boxed{R_s=R+\varepsilon=0.20\,\mathrm m.}
$$

En el módulo geométrico del integrador se añade una reserva adicional de $0.05\,\mathrm m$ para obtener una separación mínima nominal de $0.25\,\mathrm m$. Para autorizar y supervisar el giro integrado se utiliza una guarda más exigente de $0.30\,\mathrm m$ frente a la geometría representada y los puntos LiDAR disponibles. No equivale a una certificación completa de colisión.

## 3. Percepción de una apertura lateral

### 3.1. ¿Por qué una distancia grande no basta?

Cuando una pared termina, determinados rayos laterales dejan de encontrar la superficie que habrían alcanzado en un pasillo continuo. Sin embargo, un retorno largo, infinito o ausente también puede proceder de ruido, alcance máximo o geometría distinta. Por eso **no se considera una apertura confirmada a partir de un solo rayo**.

### 3.2. Distancia esperada si la pared continúa


![Geometría del pasillo en L](imagenes/rayo_LiDAR_en_pasillo.png)

En un pasillo recto, si la pared está a distancia perpendicular $d$ del sensor y un rayo forma un ángulo $\alpha$ con el eje frontal, su componente perpendicular es $r\lvert\sin\alpha\rvert$. Para alcanzar la pared:

$$
r\lvert\sin\alpha\rvert=d.
$$

Despejando, obtenemos:

$$
\boxed{r_{\mathrm{esperado}}\approx\frac{d}{\lvert\sin\alpha\rvert}.}
$$

Esta expresión depende de que la pared sea recta, paralela al avance y esté correctamente identificada; pierde sentido práctico en rayos casi paralelos a la pared, por lo que se limitan los sectores examinados.

### 3.3. Anomalía y persistencia

Comparamos la lectura real $r_{\mathrm{observado}}$ con la predicción. En los ensayos se consideró una anomalía compatible con apertura cuando:

$$
r_{\mathrm{observado}}-r_{\mathrm{esperado}}\ge0.20\,\mathrm m,
$$

u ocurría una ausencia de retorno que cumplía las comprobaciones del detector. Se buscaron rayos en $25^\circ$–$85^\circ$ a la izquierda y $275^\circ$–$335^\circ$ a la derecha.

La confirmación exigió **cinco rayos anómalos consecutivos** durante **tres barridos distintos**. La aproximación de la fase 2 exigía además al menos **tres estimaciones confirmadas** de ancho.

**Motivo:** una discontinuidad geométrica tiende a mantenerse entre rayos vecinos y barridos sucesivos, mientras que un retorno aislado puede ser espurio. Esta persistencia disminuye falsas activaciones, pero tampoco demuestra que el nuevo pasillo esté despejado.

### 3.4. ¿Qué representa el ángulo de borde?

Se identifica una transición entre rayos clasificados como anómalos y compatibles con la pared esperada. El ángulo $\widehat\alpha_a$ describe una **frontera de clasificación** muestreada por el LiDAR. No representa necesariamente la posición exacta de una arista física. Su resolución angular es solo una parte de la incertidumbre total.


### 3.5. Selección de los rayos para estimar el extremo de la pared

Una vez identificada una posible abertura, necesitamos determinar qué dirección del LiDAR corresponde aproximadamente al extremo de la pared original.

Para ello, no seleccionamos directamente un único rayo. En su lugar, buscamos una **transición entre mediciones anómalas y mediciones compatibles con la continuidad de la pared**.

Esta transición nos permite estimar dónde termina la pared original y comienza la abertura del nuevo pasillo, sin reconstruir todavía sus dos paredes.

#### 3.5.1. Identificación de los rayos que delimitan la transición

En el caso de una abertura hacia la izquierda, analizamos el sector angular comprendido entre $25^\circ$ y $85^\circ$.

Primero clasificamos las mediciones del LiDAR según su comportamiento respecto a la pared esperada:

- **Rayo compatible:** su distancia medida es aproximadamente igual a la distancia esperada si la pared continuara.
- **Rayo anómalo:** su distancia medida es considerablemente mayor que la esperada, lo que sugiere que la pared ya no se encuentra en esa dirección.
- **Rayo indeterminado:** su medición no permite establecer con suficiente confianza ninguna de las condiciones anteriores.

Después identificamos la racha más larga de rayos anómalos consecutivos.

A partir de esta racha seleccionamos dos referencias:

1. **Último rayo anómalo:** corresponde al rayo de mayor ángulo dentro de la racha identificada.
2. **Primer rayo compatible posterior:** corresponde al primer rayo cuya medición vuelve a coincidir con la pared esperada. Para encontrarlo, buscamos como máximo tres posiciones después de la racha.

**¿Por qué seleccionamos estos dos rayos?**

Porque representan dos situaciones diferentes:

- El último rayo anómalo apunta hacia una región donde la pared ya no aparece a la distancia esperada.
- El primer rayo compatible vuelve a encontrar una superficie consistente con la pared original.

Por tanto, consideramos que el extremo de la pared se encuentra aproximadamente entre ambas direcciones.

Si no encontramos un rayo compatible dentro de la separación permitida, no obtenemos una estimación del borde mediante este procedimiento.

#### 3.5.2. Cálculo del ángulo estimado

Una vez identificada la transición, seleccionamos dos ángulos:

- **$\alpha_1$:** ángulo del último rayo anómalo.
- **$\alpha_2$:** ángulo del primer rayo compatible con la pared.

Sabemos que el extremo de la pared se encuentra aproximadamente entre las direcciones de estos dos rayos.

Como no conocemos el ángulo exacto de la esquina, utilizamos el promedio de ambos:

$$
\boxed{
\widehat{\alpha}_a =
\frac{\alpha_1+\alpha_2}{2}
}
$$

**Ejemplo:**

Supongamos que identificamos:

- Último rayo anómalo: $\alpha_1=44^\circ$.
- Primer rayo compatible: $\alpha_2=46^\circ$.

Sustituimos:

$$
\widehat{\alpha}_a =
\frac{44^\circ+46^\circ}{2}
$$

Por tanto:

$$
\boxed{\widehat{\alpha}_a=45^\circ}
$$

Esto significa que estimamos que el extremo de la pared se encuentra en la dirección de $45^\circ$ respecto al eje frontal del robot.

**Importante:** no estamos midiendo directamente la esquina física. Estamos aproximando su dirección a partir de la transición entre dos rayos del LiDAR.

**¿Qué tan separados están los rayos seleccionados?**

También calculamos la mitad de la diferencia entre sus ángulos:

$$
\boxed{
\delta_\alpha =
\frac{\alpha_2-\alpha_1}{2}
}
$$

En nuestro ejemplo:

$$
\delta_\alpha =
\frac{46^\circ-44^\circ}{2}
=1^\circ
$$

Por tanto, la dirección estimada es de $45^\circ$, con un semiancho angular de $1^\circ$ entre los dos rayos seleccionados.

Este valor describe la separación angular utilizada para calcular el promedio. No representa una garantía de que la esquina real esté dentro de ese intervalo, debido al ruido del LiDAR y a las tolerancias del detector.

#### 3.5.3. Diferencia entre estimar y confirmar la abertura

Es importante distinguir dos procesos que realiza el detector.

**Estimación preliminar del borde**

Podemos obtener una estimación del extremo de la pared cuando:

- Identificamos una racha de al menos dos rayos anómalos consecutivos.
- Encontramos un rayo compatible suficientemente próximo.
- Disponemos de las mediciones necesarias para aplicar la geometría.

En este caso, calculamos una posición aproximada del extremo, pero todavía no consideramos confirmada la existencia de una abertura.

**Confirmación de la abertura**

Para confirmar una abertura, exigimos condiciones más estrictas:

- Al menos cinco rayos anómalos consecutivos.
- Persistencia de la detección durante tres barridos distintos del LiDAR.

Estas condiciones permiten reducir la probabilidad de interpretar mediciones aisladas como aberturas reales.

**Conclusión**

La identificación del extremo de la pared se realiza siguiendo una secuencia:

1. Comparar las mediciones del LiDAR con las distancias esperadas para una pared continua.
2. Identificar una racha de rayos anómalos consecutivos.
3. Seleccionar el último rayo anómalo y el primer rayo compatible posterior.
4. Calcular el ángulo intermedio entre ambas direcciones.
5. Utilizar la geometría del triángulo rectángulo para estimar la distancia longitudinal hasta el extremo de la pared.
6. Confirmar la abertura mediante la persistencia de las mediciones anómalas.

De esta manera, **no necesitamos que un rayo coincida exactamente con la esquina física**. Utilizamos la transición entre rayos para estimar su dirección y posición, lo que permite continuar posteriormente con el cálculo del ancho del nuevo pasillo.

## 4. Deducción del ancho del nuevo pasillo

### 4.1. Distancia longitudinal al fin de la pared


![Geometría del pasillo en L](imagenes/triangulo_geometrico_robot_LiDAR.png)


Una vez calculado el ángulo estimado $\widehat{\alpha}_a$, necesitamos determinar a qué distancia longitudinal se encuentra el extremo de la pared.

Para ello, utilizamos el triángulo rectángulo formado por:

- **$d_L$:** distancia perpendicular desde el LiDAR hasta la pared izquierda.
- **$\widehat{\Delta x}_L$:** distancia longitudinal estimada desde el LiDAR hasta el extremo de la pared.
- **$\widehat{\alpha}_a$:** ángulo estimado hacia dicho extremo, medido respecto al eje frontal del robot.

$$
\tan(\widehat\alpha_a)=\frac{d_L}{\widehat{\Delta x}_L}.
$$

Despejamos:

$$
\boxed{\widehat{\Delta x}_L=\frac{d_L}{\tan(\widehat\alpha_a)}.}
$$


Esta expresión estima **la separación longitudinal actual hasta el comienzo de la abertura** (no una orden directa de avanzar esa distancia completa), tomando como referencia la posición actual del LiDAR.

**Ejemplo:**

Supongamos que la pared izquierda se encuentra a:

$$
d_L=0.40\ \mathrm{m}
$$

Y que estimamos el ángulo del extremo:

$$
\widehat{\alpha}_a=45^\circ
$$

Sustituimos:

$$
\widehat{\Delta x}_L =
\frac{0.40}{\tan(45^\circ)}
$$

Como $\tan(45^\circ)=1$, obtenemos:

$$
\boxed{
\widehat{\Delta x}_L=0.40\ \mathrm{m}
}
$$

Esto significa que el inicio de la abertura se encuentra aproximadamente 40 cm por delante del LiDAR.

No significa que el nuevo pasillo tenga 40 cm de ancho. Esa dimensión se calcula posteriormente utilizando la distancia frontal.

**Estimación de un intervalo geométrico**

Como utilizamos dos rayos para aproximar el ángulo del extremo, también podemos calcular la distancia longitudinal correspondiente a cada uno:

$$
\Delta x_1 =
\frac{d_L}{\tan(\alpha_1)}
$$

$$
\Delta x_2 =
\frac{d_L}{\tan(\alpha_2)}
$$

Con estos valores construimos un intervalo geométrico preliminar:

$$
\boxed{
\Delta x_L \in
\left[
\min(\Delta x_1,\Delta x_2),
\max(\Delta x_1,\Delta x_2)
\right]
}
$$

Este intervalo permite observar cuánto varía la posición estimada del extremo al utilizar los dos ángulos que delimitan la transición.

Sin embargo, no constituye una garantía de que la esquina física esté dentro de ese intervalo, debido a las posibles variaciones de las mediciones y a las tolerancias de clasificación.


### 4.2. Relación con la pared frontal

El extremo de la pared izquierda se obtiene mediante la transición angular descrita en la sección 3.5. El **otro límite longitudinal del ancho** se obtiene de la pared frontal: no se afirma que hayamos detectado una segunda esquina mediante el mismo procedimiento.

Si el LiDAR mide una distancia frontal $d_f$ hasta la pared opuesta, la longitud entre el extremo de la pared izquierda y la pared frontal se estima por diferencia:

$$
\boxed{\widehat M_{\mathrm{nuevo}}=d_f-\widehat{\Delta x}_L.}
$$

La resta es importante: ambas longitudes se expresan longitudinalmente desde la misma referencia del sensor, bajo la hipótesis de paredes perpendiculares al avance y robot aproximadamente alineado. Así, la posición global desconocida se cancela en el modelo ideal. **No debemos sustituir esta deducción por la suposición de que el nuevo pasillo tiene siempre el mismo ancho que el inicial.**

### 4.3. Decisión experimental

En los ensayos estáticos, las estimaciones de ancho se mantuvieron próximas a $0.80\,\mathrm m$ mientras el robot avanzaba de $x\approx1.50$ a $2.10\,\mathrm m$. Sin embargo, a $x\approx1.50$ solo aparecieron cuatro anomalías consecutivas: había estimación preliminar, **pero no apertura confirmada**.

Se decidió adoptar la **mediana de las cinco estimaciones confirmadas recientes** antes de pasar a la aproximación controlada. Así se evita utilizar un ancho aislado para determinar la posición del giro.

## 5. Aproximación y parada antes del giro


![Geometría del pasillo en L](imagenes/corredor_L_y_objetivo_de_parada.png)

### 5.1. ¿Dónde queríamos detener el robot?

Si el nuevo pasillo tiene ancho $\widehat M_{\mathrm{nuevo}}$, la posición central en su dimensión transversal se encuentra a una distancia $\widehat M_{\mathrm{nuevo}}/2$ de la pared frontal. Para el ensayo inicial no se pretendió ocupar exactamente ese centro: se conservó una **reserva adicional de 0.060 m antes de alcanzarlo**.

Así, la distancia de parada, medida desde el centro de referencia del robot, es:

$$
\boxed{d_{\mathrm{parada,centro}}=\frac{\widehat M_{\mathrm{nuevo}}}{2}+0.060.}
$$

La distancia que falta para llegar al objetivo se calcula como:

$$
\boxed{d_{\mathrm{restante}}=d_{\mathrm{centro,frontal}}-d_{\mathrm{parada,centro}}.}
$$

Por ejemplo, durante un diagnóstico se observó $d_{\mathrm{centro}}=1.097\,\mathrm m$ y $\widehat M=0.809\,\mathrm m$:

$$
d_{\mathrm{restante}}=1.097-(0.809/2+0.060)=0.6325\,\mathrm m.
$$

El resultado es coherente con el registro de aproximadamente $0.633\,\mathrm m$.

### 5.2. Corrección por la posición del LiDAR

El sensor y el centro de referencia del robot no coinciden necesariamente. Se utilizó una compensación longitudinal provisional:

$$
d_{\mathrm{centro}}=d_{\mathrm{LiDAR}}+x_s,\qquad x_s\approx-0.035\,\mathrm m,
$$

para la geometría alineada; en la aproximación posterior se considera la proyección angular de la distancia frontal cuando corresponde. El valor $x_s$ procede de una estimación experimental y no se presenta como calibración definitiva de hardware.

### 5.3. ¿Por qué reducimos la velocidad por etapas?

El avance inicial se realiza a $0.050\,\mathrm{m/s}$; después de confirmar la apertura se baja a $0.025\,\mathrm{m/s}$, y en el tramo final de la aproximación aislada se utiliza $0.015\,\mathrm{m/s}$. Esto permite disminuir el desplazamiento entre observaciones y órdenes de parada cerca del objetivo.

Se reutilizan las correcciones laterales y angulares de la fase 1. Cuando la pared izquierda deja de estar disponible, la pared derecha constituye una referencia estable:

$$
\boxed{e_y=\frac{M_{\mathrm{inicial}}}{2}-d_R.}
$$

Esta ecuación es válida como estimación lateral **solo si** el ancho de referencia y la medición perpendicular derecha siguen siendo adecuados.

## 6. Comprobación geométrica del espacio disponible para girar


![Geometría del pasillo en L](imagenes/Comprobacion_geometrica_del_giro_seguro.png)

### 6.1. ¿Por qué no basta con alcanzar el punto de parada?

En la sección 5 estimamos una posición longitudinal desde la cual iniciar el giro hacia el nuevo pasillo. **Alcanzar esa posición no demuestra, por sí solo, que el robot pueda rotar con suficiente separación respecto a las paredes.** Una esquina en L contiene tramos de pared de longitud finita y extremos próximos a la trayectoria del robot.

Por ejemplo, frente a una pared larga puede resultar útil la distancia perpendicular. Pero cuando el robot se encuentra más allá del extremo de un tramo, la perpendicular a la *recta infinita* puede caer en una zona donde ya no existe pared. En tal caso, el punto más cercano de la pared real es uno de sus extremos y la distancia relevante es diagonal.

Por eso distinguimos tres cuestiones:

1. **Geometría nominal:** ¿cuál es la distancia desde el centro del robot hasta cada segmento de pared del escenario?
2. **Percepción LiDAR:** ¿qué separación existe respecto a los puntos de obstáculos observados actualmente?
3. **Decisión de maniobra:** ¿se cumplen además la posición, la orientación, el reposo y la persistencia exigidos para autorizar el giro?

### 6.2. Deducción de la distancia de un punto a un segmento

Representamos el centro del robot por $C=(x_C,y_C)$ y un tramo de pared por el segmento cuyos extremos son $A=(x_A,y_A)$ y $B=(x_B,y_B)$, con $A\ne B$. Buscamos el punto **$Q$ perteneciente al segmento $AB$** que queda más cerca del centro $C$.

**Paso 1. Representar los puntos de la recta.**

Definimos los vectores:

$$
\mathbf v=B-A,\qquad \mathbf w=C-A.
$$

Los puntos de la recta que pasa por $A$ y $B$ se expresan como:

$$
Q(t)=A+t(B-A).
$$

El parámetro $t$ indica dónde queda el punto respecto al segmento:

- $t=0$: punto $A$.
- $t=1$: punto $B$.
- $0<t<1$: punto interior del segmento.
- $t<0$ o $t>1$: punto sobre la prolongación de la recta, **fuera de la pared real**.

**Paso 2. Encontrar la proyección sobre la recta.**

Queremos minimizar la distancia al cuadrado:

$$
D(t)=\|C-Q(t)\|^2=\|\mathbf w-t\mathbf v\|^2.
$$

Al desarrollar y derivar con respecto a $t$:

$$
D(t)=\mathbf w\cdot\mathbf w-2t(\mathbf w\cdot\mathbf v)+t^2(\mathbf v\cdot\mathbf v),
$$

$$
D'(t)=-2(\mathbf w\cdot\mathbf v)+2t(\mathbf v\cdot\mathbf v).
$$

Igualando a cero obtenemos la proyección sobre la **recta infinita**:

$$
\boxed{t^*=\frac{(C-A)\cdot(B-A)}{\|B-A\|^2}}
$$

**Paso 3. Restringir el punto a la pared real.**

Como el tramo existe únicamente entre $A$ y $B$, limitamos el parámetro al intervalo $[0,1]$:

$$
\boxed{\widehat t=\min(1,\max(0,t^*))}
$$

De esta forma, si la proyección cae fuera del segmento, seleccionamos el extremo correspondiente.

**Paso 4. Obtener el punto y la distancia mínimos.**

$$
Q=A+\widehat t(B-A)
$$

$$
\boxed{d(C,AB)=\|C-Q\|}
$$

En conclusión, el cálculo contempla **tres casos**: la perpendicular cae dentro del tramo, o el punto más cercano es $A$, o el punto más cercano es $B$. Esta es la diferencia con calcular únicamente una distancia perpendicular a una recta sin extremos.

### 6.3. Ejemplo: la distancia al extremo interior de la esquina

Para ilustrar el segundo caso, tomamos una posición nominal próxima a la parada:

$$
C=(2.54,\,0.00)\ \mathrm m
$$

Y un extremo interior representado por:

$$
A=(2.20,\,0.40)\ \mathrm m.
$$

Si el tramo vertical parte desde $A$ hacia valores crecientes de $y$, la proyección perpendicular de $C$ sobre la recta vertical cae **por debajo de $A$**, fuera del tramo. Por ello, el punto más próximo del segmento es $Q=A$.

La distancia es:

$$
d(C,A)=\sqrt{(2.54-2.20)^2+(0.00-0.40)^2}
$$

$$
\boxed{d(C,A)\approx0.525\ \mathrm m}
$$

No obtenemos esta distancia tomando únicamente el desplazamiento horizontal $|2.54-2.20|=0.34\ \mathrm m$, porque el tramo vertical **no existe** a la altura $y=0.00\ \mathrm m$.

*Este cálculo es un ejemplo basado en la geometría nominal descrita en los análisis; las coordenadas utilizadas en cada simulación deben contrastarse con el SDF correspondiente.*

### 6.4. Distancia mínima respecto a los segmentos del escenario

Para representar la esquina, el análisis geométrico del integrador considera **cinco segmentos nominales de pared**. Si los denotamos por $S_1,\ldots,S_5$, calculamos para cada uno la distancia desde el centro estimado $C$:

$$
d_i=d(C,S_i).
$$

Seleccionamos la menor de esas distancias:

$$
\boxed{d_{\min,\mathrm{mapa}}(C)=\min_{i=1,\ldots,5}d(C,S_i)}
$$

El resultado identifica la **separación nominal más pequeña entre el centro y las paredes representadas**. No es todavía la holgura libre del contorno del robot: para estimar esa holgura debemos considerar su radio conservador $R$.

Por ejemplo, si la distancia del centro a la pared más próxima es $0.40\ \mathrm m$ y $R=0.15\ \mathrm m$, la holgura conservadora correspondiente sería aproximadamente:

$$
h\approx0.40-0.15=0.25\ \mathrm m.
$$

En el análisis de la pose previa al giro se registraron separaciones nominales de aproximadamente **0.402 m a la pared derecha, 0.457 m al frente y 0.526 m al extremo interior de la pared izquierda**. Entre esas tres referencias, la menor es $0.402\ \mathrm m$.

**Precisión:** esos valores son resultados del análisis nominal para la pose estudiada; no deben confundirse con una medición continua de todas las paredes ni con una garantía de ausencia de colisiones.

### 6.5. ¿Qué límites de separación utilizamos?

En la fase 2 empleamos una envolvente circular conservadora y reservas adicionales de seguridad:

| Parámetro | Valor | Interpretación |
|---|---:|---|
| $R$ | $0.15\ \mathrm m$ | Radio conservador de la envolvente del robot. |
| $\varepsilon$ | $0.05\ \mathrm m$ | Primera reserva sobre la envolvente. |
| $\eta$ | $0.05\ \mathrm m$ | Reserva adicional del análisis geométrico. |
| $R_s=R+\varepsilon$ | $0.20\ \mathrm m$ | Separación centro-pared asociada a la envolvente con margen. |
| $R_s+\eta$ | $0.25\ \mathrm m$ | Umbral nominal de supervisión general. |
| $d_{\mathrm{giro}}$ | $0.30\ \mathrm m$ | Umbral nominal más estricto empleado para la autorización y la supervisión del giro integrado. |

Por tanto:

$$
\boxed{R_s=R+\varepsilon=0.15+0.05=0.20\ \mathrm m}
$$

$$
\boxed{d_{\mathrm{segura}}=R_s+\eta=0.25\ \mathrm m}
$$

Y para la comprobación de giro se exige una separación nominal mayor:

$$
\boxed{d_{\min}\geq0.30\ \mathrm m}
$$

El umbral de 30 cm se aplica a distancias **medidas desde el centro de referencia**, no al espacio libre que queda después de descontar el radio del robot. Su cumplimiento, por sí solo, tampoco prueba que todas las posiciones de una rotación futura estén despejadas.

### 6.6. Comprobación complementaria con los puntos del LiDAR

La evaluación anterior utiliza segmentos y una pose estimada, por lo que depende de la geometría nominal del escenario. Para incorporar las observaciones actuales, también podemos comparar el centro de referencia del robot con los puntos de obstáculo detectados por el LiDAR.

Para cada medición polar válida $(r_i,\alpha_i)$, la posición del retorno en el plano local del sensor es:

$$
P_i=(r_i\cos\alpha_i,\ r_i\sin\alpha_i).
$$

Si el origen del sensor está desplazado longitudinalmente respecto al centro del robot, debemos representar ambos en **el mismo sistema de coordenadas** antes de calcular la distancia. Con la compensación experimental usada en la sección 5, $x_s\approx-0.035\ \mathrm m$, y bajo la convención allí adoptada, el centro aparece en el marco del LiDAR aproximadamente como $C_L=(0.035,0)$.

Así, para los puntos válidos disponibles:

$$
d_i=\|P_i-C_L\|,
$$

$$
\boxed{d_{\min,\mathrm{LiDAR}}=\min_i d_i}
$$

**Dos precauciones:** el desplazamiento $x_s$ es provisional, y la distancia a los retornos LiDAR solo describe los puntos observados. Un obstáculo no detectado, un hueco entre rayos o una medición inválida no quedan descartados automáticamente.

### 6.7. ¿Qué se comprueba antes de autorizar el giro?

El recorrido integrado contempla una **parada previa**, seguida de un estado específico de comprobación (`COMPROBAR_GIRO`). La posición objetivo calculada en la sección 5 es una condición necesaria, pero no suficiente para ordenar la rotación.


Las verificaciones descritas para esta versión del integrador son:

| Comprobación | Criterio de seguridad | Propósito |
|---|---|---|
| Reposo previo | Robot detenido antes de iniciar la rotación. | Evitar comenzar el giro mientras el robot continúa avanzando. |
| Pose estimada disponible | Posición y orientación estimadas válidas. | Evaluar la posición del robot respecto al escenario. |
| Error longitudinal | $\lvert x-x_{\mathrm{obj}}\rvert\leq0.10\ \mathrm{m}$ | Comprobar que el robot se encuentra suficientemente cerca de la posición longitudinal prevista para girar. |
| Desplazamiento lateral | $\lvert y\rvert\leq0.12\ \mathrm{m}$ | Verificar que el robot permanece próximo al eje central del pasillo inicial. |
| Desviación angular previa | $\lvert\psi\rvert\leq10^\circ$ | Comprobar que el robot está aproximadamente alineado con el pasillo antes del giro. |
| Separación a segmentos nominales | $d_{\min,\mathrm{mapa}}\geq0.30\ \mathrm{m}$ | Verificar la distancia respecto a las paredes y sus extremos representados en el escenario. |
| Separación a puntos LiDAR | $d_{\min,\mathrm{LiDAR}}\geq0.30\ \mathrm{m}$ | Comprobar que los obstáculos detectados no estén demasiado cerca del robot. |
| Persistencia de las condiciones | Cinco barridos nuevos satisfactorios. | Evitar autorizar el giro a partir de una única observación favorable. |


La referencia longitudinal está vinculada al ancho estimado del nuevo pasillo:

$$
\boxed{x_{\mathrm{obj}}=X_{\mathrm{frente}}-\left(\frac{\widehat M_{\mathrm{nuevo}}}{2}+0.060\right)}
$$

Por ejemplo, si $X_{\mathrm{frente}}=3.00\ \mathrm m$ y $\widehat M_{\mathrm{nuevo}}=0.80\ \mathrm m$:

$$
x_{\mathrm{obj}}=3.00-(0.40+0.060)=2.54\ \mathrm m.
$$

En el ensayo de aproximación registrado en la sección 13.2 se utilizó $\widehat M_{\mathrm{nuevo}}=0.794\ \mathrm m$ y se obtuvo un objetivo nominal redondeado de $2.543\ \mathrm m$.

**Alcance de esta tabla:** describe los criterios atribuidos a la versión integrada en los análisis del proyecto. El documento experimental disponible demuestra la parada aproximada y los ensayos aislados, pero **no aporta por sí solo un registro completo de todas las verificaciones del estado `COMPROBAR_GIRO`**. Por tanto, no las presentamos como una validación experimental completa de ese estado.

### 6.8. Supervisión mientras el robot gira

Tras autorizar la maniobra, se ordena velocidad lineal nula:

$$
\boxed{v=0}
$$

Se controla la velocidad angular para alcanzar aproximadamente $90^\circ$, pero se mantienen guardas para interrumpir el movimiento si aparecen condiciones no permitidas. En la versión integrada descrita se contemplan:

- Separación mínima nominal a segmentos y puntos LiDAR de $0.30\ \mathrm m$.
- Tiempo máximo del giro de $15\ \mathrm s$.
- Progreso angular no superior a $105^\circ$ ni retroceso superior a $3^\circ$ respecto al sentido solicitado.
- Comprobación de llegada a la orientación objetivo según la tolerancia del controlador angular.

Por tanto, **no se autoriza el giro solamente por haber detectado una abertura ni por haber llegado a $x_{\mathrm{obj}}$**: la lógica introduce una comprobación geométrica antes y supervisión durante la maniobra.

### 6.9. Alcance y limitaciones de la comprobación

La distancia mínima a segmentos es útil para comprobar paredes y esquinas que conocemos en el escenario de prueba; la distancia a puntos LiDAR complementa esa estimación con mediciones recientes. No obstante:

- La geometría de los segmentos corresponde al **escenario nominal de prueba**, no a un mapa universal de cualquier laberinto.
- La pose estimada del robot puede tener error respecto a la pose física de Gazebo.
- Las mediciones LiDAR son discretas y pueden contener ruido, oclusiones o ausencia de retornos.
- Las verificaciones de la pose actual **no equivalen a certificar toda la trayectoria de giro por adelantado**.
- La reserva circular es una aproximación conservadora de la envolvente, no una demostración exacta de colisión para el modelo físico.

**Conclusión.** La sección 5 determina **dónde queremos detenernos**; esta sección 6 determina **qué separaciones y condiciones debemos comprobar antes y durante el giro**. La sección 7 describe **cómo controlamos la rotación** una vez autorizada.

## 7. Deducción y control del giro de 90 grados

### 7.1. ¿Por qué separamos el giro del avance?

Para cambiar de un pasillo hacia +X a otro hacia +Y, el robot debe modificar su orientación aproximadamente $+90^\circ$. Conviene reducir primero la velocidad lineal a cero para distinguir el giro de un desplazamiento lateral no deseado.

El modelo cinemático diferencial ideal es:

$$
\dot x=v\cos\theta,\qquad\dot y=v\sin\theta,\qquad\dot\theta=\omega.
$$

Con $v=0$ obtenemos $\dot x=\dot y=0$ en el modelo ideal, y solo cambia la orientación. **En Gazebo puede observarse una traslación pequeña aunque se ordene $v=0$**, como ocurrió en un ensayo.

### 7.2. Orientación objetivo

Definimos:

$$
\boxed{\theta_{\mathrm{objetivo}}=\operatorname{wrap}(\theta_0+\pi/2)}
$$

para giro a la izquierda, o $-\pi/2$ para giro a la derecha. La función `wrap` normaliza los ángulos para poder comparar diferencias sin confundir cruces de $-\pi$ y $+\pi$.

### 7.3. Giro por tramos

No usamos una velocidad angular fija hasta el final. Empleamos una orden rápida mientras falta más de $10^\circ$, una más lenta cerca del objetivo y cero al alcanzar la tolerancia:

$$
|\omega|=\begin{cases}
0.30\,\mathrm{rad/s}, & |e_{\mathrm{giro}}|>10^\circ,\\
0.10\,\mathrm{rad/s}, & 1^\circ<|e_{\mathrm{giro}}|\le10^\circ,\\
0, & |e_{\mathrm{giro}}|\le1^\circ.
\end{cases}
$$

El signo de $\omega$ depende del sentido solicitado. El lazo operó nominalmente a **20 Hz**. La reducción de velocidad cerca del objetivo disminuye el riesgo de sobrepasarlo, pero **el error de odometría no equivale automáticamente al error físico observado por Gazebo**.

## 8. Recuperación del centrado en el pasillo nuevo

### 8.1. Por qué el robot puede quedar descentrado después del giro

Una parada ligeramente anterior al centro transversal y las diferencias entre rotación ideal y física pueden dejar al robot con error lateral y angular al ingresar al nuevo pasillo. Esos errores no se corrigen únicamente ordenando un giro de 90°.

Después del primer giro real, Gazebo mostró:

$$
(x_0,y_0,\theta_0)=(2.530610,-0.004628,87.228^\circ).
$$

El eje del nuevo pasillo es $x_c=2.60\,\mathrm m$ y su dirección es $90^\circ$; por tanto:

$$
e_{y,G,0}=x_0-x_c=-0.069390\,\mathrm m=-6.939\,\mathrm{cm},
$$

$$
e_{\theta,G,0}=87.228^\circ-90^\circ=-2.772^\circ.
$$

En este pasillo orientado hacia +Y, el signo negativo de $e_y$ indica que el robot está a la **izquierda del eje del nuevo pasillo**, y debe desplazarse gradualmente hacia +X.

### 8.2. ¿Cómo corregimos si solo vemos una pared?

Al entrar a la esquina, la pared izquierda del nuevo corredor no siempre es visible o fiable. Primero se emplea la derecha:

$$
\boxed{e_y^{(1)}=\frac{M_{\mathrm{previo}}}{2}-d_R.}
$$

Con el ancho estimado $M_{\mathrm{previo}}=0.794\,\mathrm m$ y una lectura $d_R=0.470\,\mathrm m$:

$$
e_y^{(1)}=0.794/2-0.470=-0.073\,\mathrm m.
$$

Este resultado concuerda en magnitud y signo con el error físico negativo del inicio.

### 8.3. Recuperamos la ley de rumbo de la fase 1

Se reutiliza la orientación deseada limitada:

$$
\boxed{\theta_{\mathrm{obj}}=\operatorname{sat}\!\left(\frac{K_y}{K_\theta}e_y,-10^\circ,+10^\circ\right),}
$$

$$
\boxed{\omega=\operatorname{sat}\!\left(K_\theta(\theta_{\mathrm{obj}}-e_{\theta,L}),-0.30,+0.30\right),}
$$

con $K_y=2.0$ y $K_\theta=1.0$ en las unidades correspondientes. A diferencia del control de giro puntual, esta corrección **cambia gradualmente el rumbo objetivo** a medida que disminuye el desplazamiento lateral.

Ejemplo del primer diagnóstico: $e_y=-0.073\,\mathrm m$:

$$
\theta_{\mathrm{obj}}=2(-0.073)=-0.146\,\mathrm{rad}\approx-8.37^\circ.
$$

Si se estima $e_{\theta,L}\approx-2.51^\circ$, la orden prevista es aproximadamente:

$$
\omega\approx(-8.37^\circ+2.51^\circ)\frac\pi{180^\circ}=-0.102\,\mathrm{rad/s}.
$$

El signo negativo orienta el robot ligeramente a la derecha de su rumbo +Y, lo que produce una componente de avance hacia +X y reduce el error lateral negativo.

### 8.4. ¿Por qué primero puede aumentar el error angular?

Al inicio de la recuperación, el robot puede estar casi paralelo al pasillo y, aun así, demasiado desplazado. Para **trasladarse hacia el centro mientras avanza**, necesita inclinarse temporalmente hacia él. Por ello, la magnitud del error angular puede aumentar inicialmente; no es necesariamente una falla.

El objetivo es que luego, conforme se reduce $|e_y|$, también se reduzca $|\theta_{\mathrm{obj}}|$ y el robot recupere el paralelismo. Durante el primer avance se observaron aproximadamente $e_{\theta,L}=-2.56^\circ$ al inicio y $-8.84^\circ$ a los $0.051\,\mathrm m$; posteriormente disminuyó hasta $-2.55^\circ$ cerca del final de esa ejecución.

### 8.5. La segunda pared como comprobación de consistencia

Cuando ambas paredes vuelven a ser observables, se puede estimar el ancho y el error lateral sin heredar el ancho previo:

$$
\boxed{\widehat M=d_L+d_R,\qquad e_y^{(2)}=\frac{d_L-d_R}{2}.}
$$

Por ejemplo, en el diagnóstico final se registraron $d_L=0.3902395\,\mathrm m$ y $d_R=0.410\,\mathrm m$:

$$
\widehat M=0.8002395\,\mathrm m,\qquad
 e_y^{(2)}\approx-0.009880\,\mathrm m=-0.988\,\mathrm{cm}.
$$

La pose de Gazebo indicaba $-0.975\,\mathrm{cm}$, mientras la estimación basada solo en la derecha y en $M_{\mathrm{previo}}=0.794\,\mathrm m$ daba $-1.3\,\mathrm{cm}$ para $d_R=0.410\,\mathrm m$.

**Diferencia entre versiones:** el controlador **aislado** de recuperación documentado el 29/11 utilizó la pared izquierda como información diagnóstica y no la fusionaba para decidir el recentrado. El **integrador posterior** contiene lógica para elegir entre una y dos paredes bajo condiciones de compatibilidad. No debe afirmarse que esta mejora posterior quedó validada por el diagnóstico de noviembre.

### 8.6. Criterio de recuperación y su interpretación

La recuperación aislada usó tolerancias:

$$
\boxed{|e_y|\le0.012\,\mathrm m,\qquad|e_{\theta,L}|\le2^\circ.}
$$

Además exigía **cinco barridos consecutivos** y **al menos 0.20 m de desplazamiento odométrico dentro de la misma ejecución de movimiento**. Una inspección estática puede mostrar errores dentro de tolerancia, pero no cumplir el requisito de recorrido; ello explica que el diagnóstico final no declarara automáticamente la recuperación.

## 9. Integración: estados y supervisión

### 9.1. Del experimento aislado al integrador

El archivo `codigo/navegacion_l_integrada.py` reúne las etapas en **un solo nodo**, con un solo publicador de `/cmd_vel` de tipo `geometry_msgs/msg/TwistStamped` cuando se habilita movimiento. En `--diagnostico` no publica movimiento.

La secuencia de estados descrita en el integrador es:

```text
CALIBRACION
   ↓
PASILLO
   ↓ apertura izquierda confirmada
APROXIMACION
   ↓
PARADA_PRE_GIRO
   ↓
COMPROBAR_GIRO
   ↓
GIRANDO
   ↓
PARADA_POST_GIRO
   ↓
CALIBRAR_RECUPERACION
   ↓
RECUPERACION
   ↓
CONTINUACION
   ↓
PARADA_FINAL → FIN
```

Una condición insegura puede llevar a `FALLO` y ordenar parada. Las comprobaciones incluyen actualidad del LiDAR y de odometría, espacio geométrico, discrepancia angular y tiempo máximo por estado. La discrepancia LiDAR–odometría se compara mediante:

$$
\Delta_\theta=\left|\operatorname{wrap}(e_{\theta,L}-e_{\theta,O})\right|.
$$

El criterio provisional reportado es **5°** durante tres barridos y parada inmediata con diferencias mayores que **10°** en la versión integrada, bajo las demás condiciones del programa.

### 9.2. Modos de ejecución del integrador

| Modo | Alcance | Precaución |
|---|---|---|
| `--diagnostico` | Calibración y análisis pasivo sin movimiento | No confirma un recorrido por la esquina. |
| `--mover --hasta aproximacion` | Hasta la parada anterior al giro | No gira. |
| `--mover --hasta giro` | Añade comprobación y giro | Iniciar desde origen del escenario. |
| `--mover --hasta recuperacion` | Añade recuperación en el pasillo nuevo | Iniciar desde origen del escenario. |
| `--mover --hasta final` | Añade continuación y parada final | Iniciar desde origen del escenario. |

**Advertencia:** los README históricos muestran scripts en `navegacion_autonoma/` y el mundo en `escenarios/`. En esta copia organizada del repositorio el integrador está en `navegacion_autonoma/fases/fase_2_esquina_L/codigo/` y el SDF en `navegacion_autonoma/escenarios_prueba/esquina_l.sdf`. Deben utilizarse las rutas actuales y verificar la resolución de las dependencias del integrador antes de un ensayo.

### 9.3. Validación estática frente a validación real

Los archivos de pruebas `test_geometria_l.py` y `simulacion_sintetica.py` permiten revisar relaciones geométricas y rayos simulados sin Gazebo. **No sustituyen** la prueba con el simulador en marcha: el movimiento real simulado añade retardos, física, variación de sensor y diferencias entre odometría y pose física.

## 10. Problemas, decisiones y limitaciones

| Problema o hallazgo | Evidencia | Decisión o estado |
|---|---|---|
| Una medida larga podía confundirse con apertura | Rayos aislados no caracterizan por sí solos una discontinuidad | Exigir anomalías consecutivas, persistencia y ancho confirmado. |
| Al desaparecer una pared se pierde el estimador bilateral | La pared izquierda deja de estar disponible junto a la abertura | Mantener temporalmente la pared derecha y el ancho calibrado. |
| La aproximación debe terminar antes del centro nominal | El giro exige espacio y una parada controlada | Reservar 0.060 m y disminuir la velocidad. |
| El giro podría acercarse a un extremo de pared | No basta una sola lectura frontal | Evaluar distancias a segmentos y puntos visibles, con márgenes explícitos. |
| El giro odométrico y el giro físico difirieron | En L: 89.164° odométricos y 87.612° físicos relativos | Conservar comparación separada y registrar discrepancia sin atribuir una causa no demostrada. |
| La recuperación necesita inclinar temporalmente el rumbo | El error angular creció inicialmente mientras caía el lateral | Mantener rumbo objetivo limitado, heredado de la fase 1. |
| El ancho heredado sesgó el error lateral final | Una pared: −1.3 cm; dos paredes: ≈−0.988 cm | La fusión de dos paredes se plantea y aparece en versión integrada, pero requiere validación propia. |
| Alcanzar tolerancias físicas no implica éxito automático del programa aislado | El avance terminaba por distancia máxima y el diagnóstico no alcanzaba 0.20 m de recorrido | Distinguir cumplimiento geométrico de confirmación sostenida del estado. |
| Algunos comandos de los README corresponden a rutas antiguas | Estructura de carpetas reorganizada | Priorizar rutas presentes en la rama actual; preservar README como historial. |

## 11. Conclusiones

La fase 2 extendió el control de un pasillo recto a un escenario en L. Los ensayos muestran que fue posible **detectar una apertura**, **estimar geométricamente el ancho del pasillo nuevo**, **detenerse antes del centro de giro**, **ejecutar giros relativos próximos a 90°** y **reducir progresivamente los errores laterales y angulares después del giro**.

La evidencia física más clara de recuperación es el descenso del error lateral absoluto de **6.939 a 0.975 cm** y del error angular absoluto de **2.772° a 1.648°**. Sin embargo, se identificó una discrepancia de **≈1.55°** entre el giro relativo medido por odometría y el observado en Gazebo, además de una limitación del criterio automático de éxito del controlador de recuperación aislado.

La existencia de un integrador por estados es un avance de implementación, pero **su funcionamiento autónomo completo debe juzgarse con sus propios logs y pruebas**, no inferirse de la concatenación de los ensayos aislados. Esta distinción preserva la trazabilidad entre lo deducido, lo programado y lo efectivamente observado.

### Demostración experimental

En el siguiente video se presenta el recorrido autónomo completo del robot, incluyendo la aproximación a la esquina, el giro de 90°, la recuperación del centro del pasillo y la detención ante la pared final.

[![Demostración de la Fase 2](https://img.youtube.com/vi/r8THHahYMxA/0.jpg)](https://youtu.be/r8THHahYMxA)
## 12. Anexo: resumen de ecuaciones y correspondencia con código

### 12.1. Ecuaciones principales

Se conserva la numeración previa (1–16). Las expresiones complementarias de la sección 6 se señalan como (9a), (10a) y (10b) para no alterar referencias existentes.

| Nº | Ecuación | Uso |
|---|---|---|
| (1) | $e_y=(d_L-d_R)/2$ | Error lateral con dos paredes fiables. |
| (2) | $r_{\mathrm{esperado}}=d/\lvert\sin\alpha\rvert$ | Predicción del alcance lateral de una pared continua. |
| (3) | $\widehat{\Delta x}_L=d_L/\tan(\widehat\alpha_a)$ | Distancia longitudinal estimada al extremo izquierdo. |
| (4) | $\widehat M_{\mathrm{nuevo}}=d_f-\widehat{\Delta x}_L$ | Estimación del ancho de la nueva entrada. |
| (5) | $d_{\mathrm{parada,centro}}=\widehat M_{\mathrm{nuevo}}/2+0.060$ | Objetivo de aproximación antes del giro. |
| (6) | $d_{\mathrm{restante}}=d_{\mathrm{centro,frontal}}-d_{\mathrm{parada,centro}}$ | Control de distancia restante. |
| (7) | $d_{\mathrm{centro}}=d_{\mathrm{LiDAR}}+x_s$ | Aproximación de compensación longitudinal con $x_s\approx-0.035\,\mathrm m$ en condición alineada. |
| (8) | $R_s=R+\varepsilon$ | Envolvente conservadora. |
| (9a) | $t^*=((C-A)\cdot(B-A))/\lVert B-A\rVert^2$ | Proyección sobre la recta que contiene una pared. |
| (9) | $\widehat t=\operatorname{clip}(t^*,0,1)$ | Restringir la proyección al segmento. |
| (10) | $d(C,AB)=\lVert C-(A+\widehat t(B-A))\rVert$ | Distancia a pared o esquina. |
| (10a) | $d_{\min,\mathrm{mapa}}=\min_i d(C,S_i)$ | Menor separación nominal a segmentos. |
| (10b) | $d_{\min,\mathrm{LiDAR}}=\min_i\lVert P_i-C_L\rVert$ | Menor separación a puntos LiDAR válidos. |
| (11) | $\theta_{\mathrm{objetivo}}=\operatorname{wrap}(\theta_0+\pi/2)$ | Giro a la izquierda de 90°. |
| (12) | $e_y^{(1)}=M_{\mathrm{previo}}/2-d_R$ | Centrado con una pared disponible. |
| (13) | $\theta_{\mathrm{obj}}=\operatorname{sat}((K_y/K_\theta)e_y,-10^\circ,10^\circ)$ | Rumbo objetivo para recentrado. |
| (14) | $\omega=\operatorname{sat}(K_\theta(\theta_{\mathrm{obj}}-e_{\theta,L}),-0.30,0.30)$ | Seguimiento del rumbo; salida en rad/s. |
| (15) | $\widehat M=d_L+d_R$ | Estimación bilateral del ancho. |
| (16) | $\Delta_\theta=\lvert\operatorname{wrap}(e_{\theta,L}-e_{\theta,O})\rvert$ | Supervisor LiDAR–odometría. |

### 12.2. Archivos y responsabilidad

| Archivo actual del repositorio | Responsabilidad |
|---|---|
| `codigo/navegacion_l_integrada.py` | Máquina de estados y recorrido integrado en L. |
| `codigo/geometria_l.py` | Geometría de segmentos, márgenes, estimación y ley angular auxiliar. |
| `codigo/recuperacion_pasillo_l.py` | Recuperación individual y diagnósticos de control. |
| `tests/prueba_giro_90.py` | Pruebas aisladas de giro angular. |
| `tests/test_geometria_l.py` | Pruebas unitarias de geometría. |
| `tests/simulacion_sintetica.py` | Ensayos con LiDAR y cinemática idealizados. |
| `documentacion/LEEME_aproximacion_esquina_l.md` | Instrucciones históricas de la aproximación aislada. |
| `documentacion/LEEME_integracion_L.md` | Instrucciones del integrador y sus límites. |
| `../Reporte_Experimental_Navegacion_Autonoma_Fases_1_y_2.md` | Evidencia experimental detallada de ambas fases, en la carpeta superior `fases/`. |

## 13. Resultados experimentales: tablas y gráficas

**Procedencia:** cifras transcritas del reporte experimental consolidado, no regeneradas desde CSV brutos completos. Las gráficas representan **los puntos documentados**, no trayectorias continuas ni intervalos de confianza. Los archivos PNG de `imagenes/` son imágenes auxiliares para GitHub y Obsidian.

### 13.1. Detección de apertura y estimación del ancho

| Posición $X$ aproximada | Anomalías izquierdas | ¿Apertura confirmada? | Borde clasificado | Ancho nuevo reportado |
|---|---:|---|---:|---|
| 0.00 m | 0 | No | — | — |
| 1.50 m | 4 consecutivas | **No** | 28.56° preliminar | 0.788–0.814 m; media de 31 estimaciones ≈0.8008 m |
| 1.90 m | ≈26 | Sí | 50.61° | 0.797–0.816 m; mediana ≈0.806 m |
| 2.10 m | ≈43–44 | Sí | 71.66° | 0.797–0.807 m; mediana ≈0.80 m |

![Estimación del ancho del nuevo pasillo](imagenes/04_ancho_apertura.png)


### 13.2. Aproximación al centro de giro

| Magnitud | Resultado observado |
|---|---:|
| Ancho original calibrado | 0.799 m |
| Ancho nuevo usado para el objetivo | 0.794 m |
| Objetivo longitudinal calculado | $x_{\mathrm{obj}}=2.543\,\mathrm m$ |
| Posición final de Gazebo | $x_G=2.543400\,\mathrm m$ |
| Diferencia entre la pose observada y el objetivo redondeado | +0.000400 m |
| Distancia anterior al centro nominal $x_c=2.60\,\mathrm m$ | 0.056600 m (5.66 cm) |
| Orientación física final | −0.383° |
| Estado | Reposo; aún sin giro |

La diferencia de **0.4 mm** se obtiene al comparar una pose de Gazebo con un objetivo nominal **redondeado**: no mide una precisión general submilimétrica del sistema.

### 13.3. Diez giros aislados

| Ensayo | Sentido | Giro odométrico final | Error absoluto odométrico | Rotación residual tras parada |
|---|---|---:|---:|---:|
| I1 | Izquierda | +89.068° | 0.932° | 0.0458° |
| I2 | Izquierda | +89.051° | 0.949° | 0.0344° |
| I3 | Izquierda | +89.343° | 0.657° | 0.0687° |
| I4 | Izquierda | +89.326° | 0.674° | 0.1203° |
| D0 | Derecha, exploratorio | −89.068° | 0.932° | 0.0401° |
| DP | Derecha, exploratorio | −89.303° | 0.697° | 0.0974° |
| D1 | Derecha | −89.280° | 0.720° | 0.1146° |
| D2 | Derecha | −89.068° | 0.932° | 0.0115° |
| D3 | Derecha | −89.268° | 0.732° | 0.1203° |
| D4 | Derecha | −89.346° | 0.654° | 0.0172° |

![Errores en giros aislados](imagenes/01_giros_aislados.png)

**Resumen:** calculado con los valores mostrados y redondeados en la tabla, en el bloque principal de ocho giros (I1–I4, D1–D4), el error absoluto odométrico medio fue **≈0.781°**; por dirección, **≈0.803°** izquierda y **≈0.760°** derecha. Los diez ensayos quedaron dentro de ±1° **según odometría**. Los ensayos D0 y DP fueron exploratorios y no se incluyen en esa media de ocho. En los diez ensayos, la rotación residual media tras parar fue **0.0670°**.

### 13.4. Giro real dentro de la L: odometría y Gazebo

| Medición | Resultado |
|---|---:|
| Giro relativo ordenado | +90° |
| Giro relativo medido por odometría | +89.164° |
| Error relativo según odometría | 0.836° |
| Giro relativo según poses de Gazebo | +87.612° |
| Error físico relativo de giro | 2.388° |
| Diferencia entre ambas rotaciones relativas | ≈1.552° |
| Traslación física del origen del modelo en Gazebo | ≈1.43 cm |
| Traslación relativa reportada por odometría | ≈0.0000 m |

En este ensayo, el giro satisfizo la tolerancia **odométrica** de 1°, pero **no** la tolerancia física equivalente medida en Gazebo. Una rotación global final de **87.228°** no debe confundirse con la rotación **relativa** de **87.612°**.

### 13.5. Recuperación: evolución del error lateral y angular

| Estado | $X_G$ (m) | $Y_G$ (m) | Yaw físico | Error lateral físico | Error angular físico |
|---|---:|---:|---:|---:|---:|
| Después del giro | 2.530610 | −0.004628 | 87.228° | −6.939 cm | −2.772° |
| Tras primer avance acotado (hasta 0.55 m) | 2.579640 | 0.544444 | 87.659° | −2.036 cm | −2.341° |
| Tras segundo avance acotado (hasta 0.30 m) | 2.590250 | 0.845122 | 88.352° | −0.975 cm | −1.648° |


### 13.6. Diagnóstico final: una pared frente a dos paredes

| Estimación | Cálculo | Resultado ilustrativo |
|---|---|---:|
| Solo pared derecha, ancho heredado | $0.794/2-0.410$ | −1.300 cm |
| Ambas paredes | $(0.3902395-0.410)/2$ | −0.988 cm |
| Pose física de Gazebo | $2.590250-2.60$ | −0.975 cm |

Esta comparación explica por qué la observación de ambas paredes **puede** mejorar el cálculo, pero no constituye una validación dinámica de fusión ni una medición garantizada a nivel submilimétrico.

### 13.7. Matriz de validación y trabajo aún abierto

| Capacidad | Evidencia disponible | Estado según las fuentes |
|---|---|---|
| Detectar abertura izquierda | Ensayos estáticos con confirmación en $x\approx1.90$ y $2.10$ m | Validada en este escenario |
| Estimar ancho nuevo | Estimaciones alrededor de 0.80 m | Coherencia geométrica observada |
| Detenerse antes del giro | Pose de Gazebo y objetivo redondeado | Validada en ensayo aislado |
| Girar 90° en zona despejada | Diez giros dentro de ±1° según odometría | Validación odométrica, no física universal |
| Girar 90° dentro de la L | Giro relativo físico 87.612° | Diferencia física detectada; requiere estudio |
| Reducir errores tras el giro | Tres poses de Gazebo durante recuperación | Mejora física observada |
| Confirmar recuperación automáticamente en ensayo aislado | No se alcanzó estado confirmado en los logs citados | Pendiente |
| Comprobación geométrica antes del giro | Descripción de guardas y análisis nominal de distancias | Diseño documentado; sin registro completo de las cinco verificaciones del estado integrado en las fuentes de resultados |
| Integración completa y continua | Existe `navegacion_l_integrada.py` y sus pruebas sintéticas | No demostrada por el reporte del 29/11; requiere evidencia de ejecución integrada |

