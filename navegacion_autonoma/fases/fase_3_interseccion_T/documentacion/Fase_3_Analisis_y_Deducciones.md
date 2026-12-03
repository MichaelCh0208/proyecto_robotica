# Fase 3 — Navegación autónoma en una intersección en T

**Proyecto:** navegación autónoma con TurtleBot3 Burger  
**Plataforma:** Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic  
**Alcance:** reconocer dos aberturas laterales, estimar el centro de la intersección, aproximarse, girar hacia el pasillo elegido, recuperar las referencias y detenerse ante la pared final.

> **Criterio de evidencia.** Este documento reconstruye las deducciones y decisiones a partir de los cinco scripts de la fase 3 y `escenarios_prueba/interseccion_t.sdf`. Se distinguen configuraciones del programa, cálculos geométricos y resultados efectivamente medidos. El ZIP analizado no aporta CSV históricos de la fase 3; las gráficas aquí incluidas son **esquemas o funciones analíticas**, no trayectorias medidas en Gazebo.

## Índice

1. [Planteamiento y relación con las fases anteriores](#1-planteamiento-y-relación-con-las-fases-anteriores)
2. [Geometría del escenario y convenciones](#2-geometría-del-escenario-y-convenciones)
3. [Detección simultánea de las dos aberturas](#3-detección-simultánea-de-las-dos-aberturas)
4. [Deducción del centro longitudinal de la T](#4-deducción-del-centro-longitudinal-de-la-t)
5. [Aproximación y parada en la intersección](#5-aproximación-y-parada-en-la-intersección)
6. [Comprobaciones de seguridad para girar](#6-comprobaciones-de-seguridad-para-girar)
7. [Deducción y control del giro de 90 grados](#7-deducción-y-control-del-giro-de-90-grados)
8. [Entrada y recuperación en el nuevo pasillo](#8-entrada-y-recuperación-en-el-nuevo-pasillo)
9. [Seguimiento hasta la pared final](#9-seguimiento-hasta-la-pared-final)
10. [Integración por estados y decisiones de diseño](#10-integración-por-estados-y-decisiones-de-diseño)
11. [Problemas y limitaciones](#11-problemas-y-limitaciones)
12. [Resumen de ecuaciones y archivos](#12-resumen-de-ecuaciones-y-archivos)
13. [Resultados: tablas y gráficas](#13-resultados-tablas-y-gráficas)

---

## 1. Planteamiento y relación con las fases anteriores

### 1.1. ¿Qué cambia respecto a la esquina en L?

En la **fase 1** desarrollamos el seguimiento y centrado en un pasillo recto. En la **fase 2** utilizamos la desaparición de una pared lateral y una pared frontal para localizar una abertura, estimar su ancho y realizar un giro. La **fase 3** introduce dos posibilidades de giro en un mismo punto: **izquierda y derecha**, mientras el avance frontal termina en una pared.

No basta con confirmar una sola abertura. Necesitamos que **ambas observaciones** sean compatibles con una misma intersección: si los dos bordes estimados ubican el centro a distintas distancias, el robot no debe asumir automáticamente que está ante una T regular.

### 1.2. Método incremental empleado

El repositorio separa las pruebas en diagnóstico pasivo, aproximación, giro, recuperación y seguimiento final. Esta secuencia permite validar cada decisión antes de agregar la siguiente: una detección correcta no garantiza una parada correcta; una parada correcta no demuestra que el giro y el recentrado hayan terminado bien.

## 2. Geometría del escenario y convenciones

![Geometría nominal de la T](imagenes/01_geometria_T.png)


### 2.1. Convenciones LiDAR y odometría

El LiDAR define $0^\circ$ hacia delante, $90^\circ$ hacia la izquierda y $270^\circ$ hacia la derecha. Las distancias hacia adelante se expresan inicialmente **respecto al sensor**. La odometría se utiliza después para congelar y seguir una meta de desplazamiento; no se confunde con la pose física de referencia mostrada por Gazebo.

## 3. Detección simultánea de las dos aberturas

### 3.1. ¿Qué observamos para reconocer una T?

Reutilizamos el detector de aberturas de la fase 2 (`soporte_integracion/detector_aperturas_v2.py`): para cada lado compara las distancias observadas en un sector del LiDAR con las que se esperarían si una pared continuara. Una secuencia persistente de mediciones que «atraviesan» la posición de la pared esperada sugiere una abertura. La confirmación lateral requiere las condiciones internas del detector, no un único rayo largo.

Aquí ejecutamos **dos detectores independientes**: uno para la pared izquierda y otro para la derecha. La existencia de ambos resultados es necesaria, pero todavía insuficiente: debemos comprobar que corresponden longitudinalmente a la misma intersección.

### 3.2. Selección del borde cercano

Para cada abertura se reutiliza la transición entre rayos anómalos y rayos compatibles con la pared original. De la fase 2 proviene la estimación de la dirección del borde. Con el ángulo del rayo de transición y la separación lateral se obtiene una distancia longitudinal local, que llamaremos $b_I$ para la izquierda y $b_D$ para la derecha.

$$
\widehat b_I\approx\frac{d_I}{|\tan\widehat\alpha_I|},\qquad
\widehat b_D\approx\frac{d_D}{|\tan\widehat\alpha_D|}.
$$

Estas distancias son **estimaciones del extremo cercano a cada abertura**; no son coordenadas globales ni miden directamente la longitud completa de los pasillos laterales. La fórmula ideal presupone una pared aproximadamente paralela al pasillo de entrada y un sensor aproximadamente alineado.

### 3.3. ¿Qué añade la confirmación temporal?

En `diagnostico_interseccion_t.py`, una estimación de T es temporalmente válida si ambos detectores indican abertura, se pueden calcular ambos centros y su diferencia no supera el umbral. Para considerar la T confirmada se exigen **cinco barridos consecutivos válidos**. La persistencia evita autorizar la aproximación con una coincidencia aislada, pero no demuestra que ambos pasillos laterales estén despejados.

## 4. Deducción del centro longitudinal de la T

### 4.1. La pared frontal como límite común

El modelo geométrico de esta intersección en T incluye una pared frontal situada a una distancia $f$ del LiDAR.

![Geometría nominal de la T](imagenes/aberturas_y_centros_pasillo_T.png)

Para cada abertura lateral, el espacio libre comienza en el extremo de la pared correspondiente y termina en el plano de la pared frontal.


Definimos:

- **$b_I$:** distancia longitudinal desde el LiDAR hasta el inicio de la abertura izquierda.
- **$b_D$:** distancia longitudinal desde el LiDAR hasta el inicio de la abertura derecha.
- **$f$:** distancia longitudinal desde el LiDAR hasta la pared frontal.
- **$M_I$:** ancho longitudinal estimado de la abertura izquierda.
- **$M_D$:** ancho longitudinal estimado de la abertura derecha.

Como ambas aberturas comparten la pared frontal como límite, podemos calcular sus anchos restando la posición de cada borde a la distancia frontal:

$$
\boxed{\widehat M_I=f-b_I}
$$

$$
\boxed{\widehat M_D=f-b_D}
$$

**¿Cómo determinamos el centro de cada abertura?**

Sabemos que el centro geométrico de una abertura se encuentra a la mitad de su ancho.

Por ejemplo, para la abertura izquierda:

$$
\frac{\widehat M_I}{2}
$$

Sin embargo, esta expresión representa la distancia **desde el inicio de la abertura hasta su centro**, no desde el LiDAR.

Como nuestro sistema de referencia se encuentra en el LiDAR, debemos considerar primero la distancia hasta el borde izquierdo detectado.

Por tanto, la distancia longitudinal desde el LiDAR hasta el centro de la abertura izquierda es:

$$
\boxed{C_I=b_I+\frac{\widehat M_I}{2}}
$$

Sustituyendo la expresión del ancho:

$$
C_I=b_I+\frac{f-b_I}{2}
$$

Desarrollamos:

$$
C_I=\frac{2b_I+f-b_I}{2}
$$

Finalmente:

$$
\boxed{C_I=\frac{b_I+f}{2}}
$$

Aplicando el mismo razonamiento a la abertura derecha:

$$
C_D=b_D+\frac{\widehat M_D}{2}
$$

Sustituyendo $\widehat M_D=f-b_D$:

$$
\boxed{C_D=\frac{b_D+f}{2}}
$$

**Ejemplo geométrico**

Supongamos que el LiDAR identifica los siguientes valores para la abertura izquierda:

$$
b_I=0.40\ \mathrm{m}
$$

$$
f=1.20\ \mathrm{m}
$$

Primero calculamos el ancho:

$$
\widehat M_I=1.20-0.40=0.80\ \mathrm{m}
$$

La mitad de ese ancho es:

$$
\frac{\widehat M_I}{2}=0.40\ \mathrm{m}
$$

Pero el centro de la abertura no se encuentra a 0.40 m del LiDAR, porque la abertura comienza 0.40 m por delante del sensor.

Por tanto, debemos sumar ambas distancias:

$$
C_I=0.40+0.40
$$

$$
\boxed{C_I=0.80\ \mathrm{m}}
$$

Esto significa que el centro de la abertura izquierda está aproximadamente a 80 cm por delante del LiDAR.


### 4.2. ¿Cómo decidimos si los dos centros corresponden a una T?


![Geometría nominal de la T](imagenes/centro_estimado_en_interseccion_T.png)

Comparamos las estimaciones:

$$
\boxed{\Delta_C=|C_I-C_D|.}
$$

En el diagnóstico pasivo, exigimos $\Delta_C\leq0.08\,\mathrm m$ y un ancho individual entre $0.45$ y $1.15\,\mathrm m$. Estos son **umbrales provisionales del diagnóstico**, no tolerancias metrológicas calibradas.

Si ambas estimaciones son compatibles, obtenemos la posición relativa de referencia:

$$
\boxed{s_*=\frac{C_I+C_D}{2}.}
$$

Esto **no es una media de coordenadas globales**: $s_*$ señala cuántos metros hacia adelante se encuentra, aproximadamente, el centro de la T desde el LiDAR en el instante de observación.

**Ejemplo puramente aritmético:** si $f=1.40\,\mathrm m$, $b_I=0.60\,\mathrm m$ y $b_D=0.62\,\mathrm m$, entonces $C_I=1.00\,\mathrm m$, $C_D=1.01\,\mathrm m$, $\Delta_C=0.01\,\mathrm m$ y $s_*=1.005\,\mathrm m$. No corresponde a una medición registrada.


## 5. Aproximación y parada en la intersección

### 5.1. ¿Cómo convertimos la posición estimada del centro en una meta?

En la sección anterior calculamos la distancia longitudinal desde el LiDAR hasta el centro estimado de la intersección:

$$
\boxed{s_*=\frac{C_I+C_D}{2}}
$$

Este valor indica cuánto se encuentra adelantado el centro de la T respecto al sensor en el instante de observación.

Sin embargo, **no podemos interpretar directamente esta distancia como una posición fija**, porque cambia conforme el robot avanza.

Por ejemplo, si inicialmente estimamos que el centro se encuentra a 0.80 m, después de avanzar 0.20 m debería encontrarse aproximadamente a 0.60 m.

Además, las nuevas mediciones del LiDAR pueden producir pequeñas variaciones en la estimación.

Por ello, una vez reconocida la T y comprobado que el robot todavía está suficientemente centrado y alineado, decidimos **congelar una posición objetivo utilizando la odometría**.

De esta manera, el robot puede aproximarse a una meta fija sin depender continuamente de las fluctuaciones de la detección.

#### 5.1.1. Compensación por la posición del LiDAR

El LiDAR y el centro de referencia del robot no coinciden exactamente.

En nuestro modelo utilizamos una compensación longitudinal provisional:

$$
x_{\mathrm{offset}}\approx-0.035\ \mathrm{m}
$$

El signo negativo indica que el LiDAR se considera aproximadamente 3.5 cm detrás del centro de referencia del robot.

Por tanto, convertimos la distancia estimada desde el LiDAR en una distancia desde el centro del robot:

$$
\boxed{s_{\mathrm{robot}}=s_*+x_{\mathrm{offset}}}
$$

**Ejemplo:**

Si estimamos:

$$
s_*=0.80\ \mathrm{m}
$$

Entonces:

$$
s_{\mathrm{robot}}=0.80-0.035
$$

$$
\boxed{s_{\mathrm{robot}}=0.765\ \mathrm{m}}
$$

Esto significa que el centro de referencia del robot debe avanzar aproximadamente 76.5 cm para alcanzar la posición longitudinal estimada.

Esta compensación procede de una estimación experimental y no constituye una calibración física definitiva.

#### 5.1.2. Conversión de la distancia a una posición odométrica

Una vez obtenida la distancia desde el centro del robot, necesitamos establecer una posición objetivo en el plano.


![Geometría nominal de la T](imagenes/conversion_de_distancia_a_posicion_odometrica.png)

Consideramos:

- **$P_0=(x_0,y_0)$:** posición odométrica del robot cuando se fija la meta.
- **$\psi_0$:** orientación del robot en ese instante.
- **$s_{\mathrm{robot}}$:** distancia longitudinal que debe recorrer.

La orientación del robot permite construir un vector unitario en la dirección de avance:

$$
\mathbf{u}_0=(\cos\psi_0,\sin\psi_0)
$$

Multiplicando este vector por la distancia a recorrer, obtenemos el desplazamiento deseado:

$$
\Delta P=s_{\mathrm{robot}}\mathbf{u}_0
$$

Finalmente, sumamos el desplazamiento a la posición inicial:

$$
\boxed{
P_{\mathrm{meta}}=
P_0+s_{\mathrm{robot}}(\cos\psi_0,\sin\psi_0)
}
$$

**¿Qué significa esta ecuación?**

Estamos convirtiendo una distancia relativa obtenida mediante el LiDAR en una posición fija expresada en el sistema de referencia de la odometría.

Por ejemplo, si el robot está orientado hacia el eje positivo $X$, entonces:

$$
\psi_0=0^\circ
$$

Como:

$$
\cos0^\circ=1,\qquad \sin0^\circ=0
$$

Obtenemos:

$$
P_{\mathrm{meta}}=(x_0+s_{\mathrm{robot}},y_0)
$$

Es decir, establecemos una meta hacia adelante, manteniendo aproximadamente la misma coordenada lateral.

**Una vez calculada, esta posición se conserva durante la aproximación**, aunque las nuevas mediciones del LiDAR presenten pequeñas fluctuaciones.

### 5.2. ¿Cómo calculamos la distancia que falta para llegar?

Después de establecer la meta, necesitamos conocer cuánto falta avanzar para alcanzarla.


![Geometría nominal de la T](imagenes/proyeccion_vectorial_hacia_la_meta.png)

Para ello, utilizamos:

- **$P_{\mathrm{meta}}$:** posición objetivo congelada.
- **$P$:** posición actual del robot obtenida mediante odometría.
- **$\psi_{\mathrm{ref}}$:** dirección de referencia establecida durante la detección.

Primero calculamos el vector desde la posición actual hasta la meta:

$$
P_{\mathrm{meta}}-P
$$

Sin embargo, no nos interesa únicamente la distancia geométrica entre ambos puntos.

**Queremos conocer cuánto falta recorrer sobre el eje longitudinal del pasillo inicial.**

Por ello, construimos el vector unitario de referencia:

$$
\mathbf{u}_{\mathrm{ref}}=
(\cos\psi_{\mathrm{ref}},\sin\psi_{\mathrm{ref}})
$$

Y proyectamos sobre él el vector que apunta hacia la meta:

$$
\boxed{
s_{\mathrm{restante}}=
(P_{\mathrm{meta}}-P)\cdot
(\cos\psi_{\mathrm{ref}},\sin\psi_{\mathrm{ref}})
}
$$

El producto escalar determina la componente longitudinal de la distancia restante.

**Ejemplo:**

Supongamos que el pasillo inicial está orientado hacia $+X$ y que:

$$
P_{\mathrm{meta}}=(2.50,0)
$$

$$
P=(2.00,0)
$$

Como $\psi_{\mathrm{ref}}=0^\circ$, obtenemos:

$$
s_{\mathrm{restante}}=
(0.50,0)\cdot(1,0)
$$

$$
\boxed{s_{\mathrm{restante}}=0.50\ \mathrm{m}}
$$

Esto significa que el robot todavía debe avanzar aproximadamente 50 cm sobre el eje del pasillo.

#### 5.2.1. Condición de parada

A medida que el robot se aproxima a la intersección, la distancia restante disminuye.

El controlador solicita detenerse cuando:

$$
\boxed{s_{\mathrm{restante}}\leq0.025\ \mathrm{m}}
$$

Es decir, cuando faltan como máximo 2.5 cm para alcanzar la posición longitudinal establecida.

**Importante:** esta condición utiliza la odometría. No significa que el robot termine físicamente a una distancia exacta de 2.5 cm del centro de la T.

Después de solicitar la parada, el controlador debe comprobar el reposo y las condiciones de seguridad antes de autorizar el giro.

### 5.3. Control de velocidad durante la aproximación

No utilizamos una velocidad constante durante todo el recorrido.

Dividimos el movimiento en tres etapas:

| Etapa | Velocidad lineal | Propósito |
|---|---|---|
| Búsqueda de la intersección | 0.040 m/s | Avanzar mientras se identifican las dos aberturas. |
| Aproximación al centro estimado | 0.020 m/s | Disminuir la velocidad después de confirmar la T. |
| Tramo final de aproximación | 0.012 m/s | Reducir el avance entre mediciones cerca de la meta. |

La reducción progresiva de velocidad permite que el controlador tenga mayor margen para solicitar la parada cuando el robot se aproxima al objetivo.

### 5.4. ¿Qué sucede cuando desaparecen las paredes laterales?

Mientras el robot avanza por el pasillo inicial, utiliza las mediciones de las paredes izquierda y derecha para estimar su desplazamiento lateral y su orientación.

Sin embargo, al aproximarse a una intersección en T, ambas paredes laterales pueden terminar.

Esto significa que el LiDAR deja de proporcionar las mismas referencias geométricas que utilizábamos durante el seguimiento de un pasillo recto.

Si continuáramos aplicando las ecuaciones de centrado con mediciones que ya no corresponden a las paredes originales, podríamos obtener correcciones incorrectas.

Por ello, después de confirmar la intersección, conservamos:

1. **Una posición objetivo congelada:** determina dónde queremos detener el robot.
2. **Una dirección de referencia congelada:** permite mantener aproximadamente la orientación del pasillo inicial.
3. **La odometría:** permite estimar el desplazamiento realizado aunque las paredes dejen de ser observables.

De esta manera, el controlador puede continuar temporalmente utilizando la información odométrica.

#### 5.4.1. Límite de avance sin referencias

Aunque la odometría permite estimar el desplazamiento, sus errores pueden acumularse.

Por tanto, no permitimos avanzar indefinidamente cuando faltan referencias laterales fiables.

En nuestro ensayo establecimos un límite máximo:

$$
\boxed{d_{\mathrm{sin\ referencias}}\leq0.55\ \mathrm{m}}
$$

Este valor restringe cuánto puede continuar avanzando el robot sin recuperar referencias suficientes.

Si se supera el límite permitido, el controlador debe aplicar su condición de seguridad en lugar de continuar la aproximación sin restricciones.

### 5.5. Conclusión de la aproximación

El procedimiento de aproximación a la intersección en T sigue una secuencia:

1. Detectamos las aberturas izquierda y derecha.
2. Estimamos el centro longitudinal de la intersección mediante $s_*$.
3. Convertimos esa distancia del LiDAR en una distancia desde el centro del robot.
4. Establecemos una posición objetivo utilizando la odometría.
5. Calculamos continuamente cuánto falta para alcanzar esa meta.
6. Reducimos la velocidad conforme disminuye la distancia restante.
7. Si desaparecen las referencias laterales, utilizamos temporalmente la meta y la dirección previamente establecidas.
8. Solicitamos la parada cuando la distancia longitudinal restante es igual o inferior a 0.025 m.

**La idea fundamental es que el LiDAR permite localizar inicialmente la intersección, mientras que la odometría permite aproximarse a una meta establecida a partir de esa observación.**

Una vez detenido, el robot todavía debe superar las comprobaciones geométricas y de seguridad antes de realizar el giro de 90°.

## 6. Comprobaciones de seguridad para girar

### 6.1. ¿Por qué no basta con llegar al centro?

La orden de giro no depende solo de alcanzar la meta. Antes debemos confirmar **reposo**, proximidad longitudinal y lateral al objetivo, orientación compatible con la entrada y lecturas LiDAR suficientemente despejadas. En esta fase el código **no utiliza una lista de segmentos del SDF para autorizar el giro**, a diferencia de la comprobación nominal desarrollada en la fase 2: la T se supervisa con odometría y distancias LiDAR disponibles.

### 6.2. Reposo y comprobación geométrica local



Después de `PARADA_CENTRO`, el nodo mantiene $v=0$ y espera $0.8\ \mathrm{s}$ para comprobar que el robot se ha detenido.

Antes de autorizar el giro de 90°, verifica las siguientes condiciones:

| Condición | Umbral implementado | Interpretación |
|---|---|---|
| Error longitudinal | $\lvert s_{\mathrm{restante}}\rvert\leq0.045\ \mathrm{m}$ | El robot debe encontrarse a 4.5 cm o menos de la posición longitudinal objetivo. |
| Desviación lateral odométrica | $\lvert e_{\perp}\rvert\leq0.060\ \mathrm{m}$ | El robot no debe estar desplazado lateralmente más de 6 cm respecto al eje de referencia del pasillo inicial. |
| Error de rumbo previo | $\lvert\operatorname{wrap}(\psi-\psi_{\mathrm{ref}})\rvert\leq8^\circ$ | El robot debe conservar una orientación aproximadamente paralela al pasillo inicial. |
| Reposo lineal | $\lvert v_{\mathrm{odom}}\rvert\leq0.005\ \mathrm{m/s}$ | El robot debe haber dejado prácticamente de trasladarse. |
| Reposo angular | $\lvert\omega_{\mathrm{odom}}\rvert\leq0.02\ \mathrm{rad/s}$ | El robot debe haber dejado prácticamente de rotar. |
| Distancia frontal LiDAR | $f\geq0.38\ \mathrm{m}$ | Debe existir una separación frontal de al menos 38 cm respecto a la pared que cierra el pasillo inicial. |
| Mínima lectura LiDAR válida | $d_{\min}\geq0.30\ \mathrm{m}$ | Las superficies detectadas y consideradas por el supervisor deben encontrarse al menos a 30 cm. |
| Confirmación temporal | 5 barridos nuevos satisfactorios | Las condiciones de seguridad deben mantenerse durante cinco observaciones nuevas del LiDAR. |

**Interpretación general:** alcanzar la posición longitudinal objetivo no es suficiente para comenzar el giro. También comprobamos el desplazamiento lateral, la orientación, el reposo del robot y las distancias de seguridad. El giro se autoriza cuando todas las condiciones requeridas se mantienen durante cinco barridos nuevos.

**Importante:** la distancia mínima LiDAR es la menor lectura válida del barrido, no una prueba geométrica de todos los posibles puntos de colisión. El control evita atribuir al LiDAR la certeza de que no existan obstáculos entre rayos.

## 7. Deducción y control del giro de 90 grados

### 7.1. Giro in situ

Un giro _in situ_ significa que el robot **rota sobre sí mismo sin desplazarse intencionalmente hacia adelante**.

Partimos del modelo diferencial ideal:

$$
\dot x=v\cos\psi,\qquad\dot y=v\sin\psi,\qquad\dot\psi=\omega.
$$

Al ordenar $v=0$, buscamos que la rotación cambie la orientación sin traslación intencional. Si se elige **izquierda**, el progreso angular deseado es $+\pi/2$; si se elige **derecha**, es $-\pi/2$.

Definimos $\sigma=+1$ para izquierda y $\sigma=-1$ para derecha. Con $\psi_0$ al inicio del giro, el progreso dirigido es:

$$
\boxed{p=\sigma\,\operatorname{wrap}(\psi-\psi_0).}
$$

Así podemos utilizar un solo criterio de finalización para ambos sentidos: avanzar angularmente hacia $p\approx\pi/2$. `wrap` evita errores al cruzar el intervalo de representación $[-\pi,\pi]$.

### 7.2. Control angular y comprobación final

La función `velocidad_de_giro_relativo` heredada del control de la fase 2 determina la velocidad angular a partir del progreso y del sentido. No inferimos aquí que el giro físicamente realizado mida exactamente 90°: se confirma en el programa por **odometría** y se comprueba tras un reposo adicional de $0.8\,\mathrm s$ que el error respecto a 90° no supere $5^\circ$.

El sentido elegido no modifica la detección de la T: la decisión izquierda/derecha se expresa mediante el argumento `--direccion` del ensayo.


## 8. Entrada y recuperación en el nuevo pasillo

### 8.1. ¿Por qué necesitamos una etapa de entrada?

Después de completar el giro de 90°, el robot queda orientado aproximadamente hacia el nuevo pasillo. Sin embargo, las primeras lecturas laterales del LiDAR todavía pueden corresponder a los bordes de la intersección y no a las paredes longitudinales del nuevo pasillo.

Por tanto, **no podemos utilizar inmediatamente esas mediciones para corregir el centrado**.

Dividimos el procedimiento en dos etapas: entrar de forma controlada y recuperar las referencias laterales confiables.

### 8.2. Entrada inicial mediante odometría

En el estado `ENTRAR_RAMAL`, el robot comienza a avanzar utilizando la orientación alcanzada después del giro y una referencia odométrica.

Durante este movimiento aplica pequeñas correcciones para conservar aproximadamente el rumbo:

$$
\boxed{
\omega=\operatorname{sat}
(-1.5e_\psi-0.9e_\perp,-0.10,+0.10)
}
$$

Donde:

- **$e_\psi$:** error angular respecto al rumbo de entrada.
- **$e_\perp$:** desplazamiento lateral respecto a la trayectoria de referencia.

El avance máximo permitido sin confirmar paredes confiables es de **0.78 m**. También se supervisan la orientación, el desplazamiento lateral y la distancia frontal.

**El objetivo de esta etapa no es centrar completamente el robot, sino avanzar de forma controlada hasta obtener referencias confiables del nuevo pasillo.**

### 8.3. Identificación de las nuevas paredes

Cuando el LiDAR detecta dos paredes compatibles con el ancho esperado, el controlador reúne cinco estimaciones angulares nuevas.

Calculamos una orientación media utilizando:

$$
\boxed{
\bar\psi=
\operatorname{atan2}
\left(
\overline{\sin\psi_i},
\overline{\cos\psi_i}
\right)
}
$$

Utilizamos este promedio circular para evitar errores cuando los ángulos se encuentran cerca del límite entre $-\pi$ y $\pi$.

La orientación estimada se compara con el rumbo de entrada. Si la diferencia supera los **8°**, se rechaza la calibración.

Cuando las referencias son compatibles, el robot puede pasar al estado `RECUPERACION`.

### 8.4. Recuperación del centrado

Una vez identificadas las paredes del nuevo pasillo, reutilizamos los principios de control lateral y angular desarrollados en las fases anteriores.

Si inicialmente solo contamos con la pared derecha confiable, estimamos el desplazamiento lateral utilizando el ancho de referencia:

$$
\boxed{
e_y^{(1)}=\frac{M_{\mathrm{ref}}}{2}-d_R
}
$$

Cuando se confirman cinco pares de paredes compatibles, utilizamos ambas distancias laterales:

$$
\boxed{
e_y^{(2)}=
\frac{\operatorname{mediana}(d_L)-\operatorname{mediana}(d_R)}{2}
}
$$

De esta manera, el robot puede comenzar la recuperación con una referencia unilateral y posteriormente utilizar las dos paredes para mejorar la estimación del centrado.

La convención de signos sigue siendo la misma: $e_y>0$ indica desplazamiento hacia la derecha respecto al rumbo actual del robot.

### 8.5. ¿Cuándo consideramos que recuperó el centrado?

Para declarar exitosa la recuperación exigimos:

| Comprobación | Condición |
|---|---|
| Error lateral | $\lvert e_y\rvert\leq0.012\ \mathrm{m}$ |
| Error angular respecto a la pared izquierda | $\lvert e_{\theta,L}\rvert\leq2^\circ$ |
| Concordancia LiDAR–odometría | Diferencia angular máxima de $5^\circ$ |
| Estabilidad | Cinco barridos satisfactorios |
| Avance después de recuperar paredes confiables | Al menos $0.15\ \mathrm{m}$ |

Estas condiciones permiten comprobar que el robot está aproximadamente centrado y alineado con el nuevo pasillo, y que las mediciones favorables se mantienen.

También establecimos límites de seguridad: el recorrido de recuperación no puede superar **1.05 m** y el tiempo máximo es de **70 s**, además de las demás comprobaciones del controlador.

## 9. Seguimiento hasta la pared final

### 9.1. Continuación del recorrido

Una vez confirmada la recuperación, el controlador entra en `SEGUIR_RAMAL`.

En este estado, el robot continúa avanzando por el nuevo pasillo utilizando nuevamente las correcciones laterales y angulares.

La velocidad nominal es de **0.040 m/s**, con reducciones a **0.025 m/s** y **0.015 m/s** conforme se aproxima a la pared final.

### 9.2. Detección de la pared y parada

Para determinar cuándo detenerse utilizamos dos umbrales de distancia frontal.

**Parada normal:**

$$
\boxed{
d_{\mathrm{normal}}=
\frac{M_{\mathrm{ref}}}{2}
-x_{\mathrm{offset}}+0.060
}
$$

**Parada de emergencia:**

$$
\boxed{
d_{\mathrm{emergencia}}=
\frac{M_{\mathrm{ref}}}{2}
-x_{\mathrm{offset}}+0.015
}
$$

La parada normal utiliza la mediana de cinco barridos frontales para reducir la influencia de lecturas aisladas.

La parada de emergencia permite detener inmediatamente el robot cuando una lectura frontal actual alcanza una distancia demasiado pequeña.

Para la configuración nominal:

$$
M_{\mathrm{ref}}=0.80\ \mathrm{m},
\qquad
x_{\mathrm{offset}}=-0.035\ \mathrm{m}
$$

Obtenemos:

$$
d_{\mathrm{normal}}=0.495\ \mathrm{m}
$$

$$
d_{\mathrm{emergencia}}=0.450\ \mathrm{m}
$$

Estos valores corresponden a los umbrales calculados para el controlador, no a mediciones finales del experimento.

## 10. Integración por estados y decisiones de diseño

### 10.1. Secuencia de desarrollo

| Ensayo o módulo | Qué añade | Límite de la prueba |
|---|---|---|
| `diagnostico_interseccion_t.py` | Dos aberturas, centros y persistencia | No mueve el robot |
| `aproximacion_interseccion_t.py` | Buscar T, fijar meta y detenerse | No gira |
| `giro_interseccion_t.py` | Giro izquierdo o derecho con seguridad | Puede detenerse tras girar |
| `recuperacion_interseccion_t.py` | Entrada al nuevo pasillo y recentrado | Puede detenerse tras recuperarse |
| `seguimiento_final_interseccion_t.py` | Seguimiento y detención frontal | Necesita validación experimental de extremo a extremo |

### 10.2. Secuencia lógica del integrador más completo

```text
ESPERA → BUSCAR_T → APROXIMAR → PARADA_CENTRO
                                ↓
                         COMPROBAR_GIRO
                                ↓
                             GIRANDO
                                ↓
                         PARADA_POST_GIRO
                                ↓
                           ENTRAR_RAMAL
                                ↓
                           RECUPERACION
                                ↓
                            SEGUIR_RAMAL
                                ↓
                          PARADA_FINAL_T
```

Los estados posteriores al giro se utilizan según la opción `--hasta`. Una anomalía o falla de seguridad puede concluir el ensayo anticipadamente con una orden de parada.

### 10.3. Restricciones operativas

**Dependencias después de reorganizar el repositorio:** los scripts de la fase 3 importan `geometria_l` y el paquete `soporte_integracion`, que en el ZIP se encuentran bajo `navegacion_autonoma/control/`, además de importar `diagnostico_interseccion_t` desde su propia carpeta. Por eso, para ejecutarlos con la estructura actual, se debe incluir el directorio compartido en `PYTHONPATH` (o instalar los módulos como paquete). Por ejemplo, desde la raíz del repositorio:

```bash
export PYTHONPATH="$PWD/navegacion_autonoma/control:$PWD/navegacion_autonoma/fases/fase_3_interseccion_T/codigo:${PYTHONPATH}"
```

Esto solo resuelve las rutas de módulos; la ejecución de ROS 2 y Gazebo requiere además el entorno ROS, el simulador, el puente y los tópicos correspondientes.

Los scripts usan `/scan`, `/odom` y, únicamente con `--mover`, publican `geometry_msgs/msg/TwistStamped` en `/cmd_vel`. Los controladores activos verifican que no exista otro publicador de movimiento. El diagnóstico pasivo no publica velocidades. El ciclo de control está programado nominalmente a 20 Hz y los estados temporales cuentan **barridos nuevos**, no múltiples iteraciones sobre el mismo barrido.


## 11. Problemas y limitaciones

| Problema observado o riesgo | Decisión adoptada | Alcance o advertencia |
|---|---|---|
| Una sola abertura no identifica una T. | Exigir la detección de aberturas a izquierda y derecha. | Dos aberturas no garantizan por sí solas que exista una intersección en T. |
| Los centros de ambas aberturas pueden discrepar. | Exigir $\lvert C_I-C_D\rvert\leq0.08\ \mathrm{m}$. | La tolerancia es experimental y no garantiza que los centros físicos coincidan exactamente. |
| La estimación del borde mediante LiDAR fluctúa. | Congelar la meta odométrica después de confirmar la intersección. | La meta deja de fluctuar, pero conserva el posible error de la estimación inicial. |
| Se pierden las referencias laterales cerca del centro. | Utilizar la proyección odométrica y limitar el avance sin referencias a 0.55 m. | La odometría permite continuar temporalmente, pero puede acumular errores. |
| Puede no existir espacio suficiente para girar. | Comprobar el reposo y las distancias de seguridad mediante LiDAR. | Las mediciones no garantizan que todo el espacio barrido durante el giro esté libre de obstáculos. |
| Las paredes del nuevo pasillo todavía no ofrecen referencias estables. | Realizar una entrada corta mediante odometría y calibrar la orientación. | Se evita utilizar prematuramente las paredes de la intersección para corregir el centrado. |
| Pueden existir discrepancias entre las estimaciones angulares. | Comparar las orientaciones estimadas mediante LiDAR y odometría, y detener ante incoherencias. | Ninguno de los dos sensores constituye una referencia absoluta libre de errores. |
| Una lectura frontal aislada puede provocar una parada incorrecta. | Utilizar una mediana de las mediciones frontales y mantener una barrera de emergencia independiente. | Los umbrales dependen de la geometría del escenario y de la compensación del sensor. |
| El README conserva rutas anteriores a la reorganización. | Utilizar las rutas actuales de `fases/fase_3_interseccion_T/codigo/`. | Los comandos históricos pueden requerir modificaciones para funcionar. |

**Video Experimental**

[![Demostración experimental](https://img.youtube.com/vi/jaxRX7n6jys/0.jpg)](https://youtu.be/jaxRX7n6jys)

## 12. Resumen de ecuaciones y archivos

### 12.1. Ecuaciones fundamentales

| Nº | Ecuación | Aplicación |
|---|---|---|
| (1) | $\widehat b\approx d/|\tan\widehat\alpha|$ | Extremo longitudinal de abertura |
| (2) | $\widehat M_I=f-b_I$, $\widehat M_D=f-b_D$ | Anchos longitudinales preliminares |
| (3) | $C_I=(b_I+f)/2$, $C_D=(b_D+f)/2$ | Centros de ambas aberturas |
| (4) | $\Delta_C=|C_I-C_D|$ | Compatibilidad de centros |
| (5) | $s_*=(C_I+C_D)/2$ | Centro local de T respecto al LiDAR |
| (6) | $s_{\mathrm{robot}}=s_*+x_{\mathrm{offset}}$ | Compensación longitudinal |
| (7) | $P_{\mathrm{meta}}=P_0+s_{\mathrm{robot}}(\cos\psi_0,\sin\psi_0)$ | Meta odométrica congelada |
| (8) | $s_{\mathrm{restante}}=(P_{\mathrm{meta}}-P)\cdot u_{\mathrm{ref}}$ | Distancia restante |
| (9) | $p=\sigma\operatorname{wrap}(\psi-\psi_0)$ | Progreso de giro dirigido |
| (10) | $e_y^{(1)}=M_{\mathrm{ref}}/2-d_R$ | Centrado unilateral |
| (11) | $e_y^{(2)}=(\widetilde d_L-\widetilde d_R)/2$ | Centrado bilateral con medianas |
| (12) | $\bar\psi=\operatorname{atan2}(\overline{\sin\psi_i},\overline{\cos\psi_i})$ | Calibración angular circular |
| (13) | $d_{\mathrm{normal}}=M_{\mathrm{ref}}/2-x_{\mathrm{offset}}+0.060$ | Parada final filtrada |
| (14) | $d_{\mathrm{emergencia}}=M_{\mathrm{ref}}/2-x_{\mathrm{offset}}+0.015$ | Parada final inmediata |

## 13. Resultados: tablas y gráficas

### 13.1. Configuración geométrica verificable en el SDF

| Magnitud | Valor nominal | Evidencia |
|---|---:|---|
| Ancho del pasillo de entrada | 0.80 m | Paredes interiores en $y=\pm0.40$ |
| Límites longitudinales de la zona transversal | $x=2.20$ y $x=3.00$ m | Geometría nominal de la T |
| Centro longitudinal nominal | $x=2.60$ m | Promedio de límites |
| Posición inicial del Burger | $(0.50,0)$ m | Elemento `<include>` del SDF |
| Ancho nominal de cada salida transversal | 0.80 m | Paredes en $x=2.20$ y $x=3.00$ m |

### 13.2. Parámetros y comprobaciones implementadas

| Etapa | Parámetro o criterio | Valor |
|---|---|---:|
| Diagnóstico | Diferencia máxima de centros | 0.08 m |
| Diagnóstico | Barridos consecutivos compatibles | 5 |
| Aproximación | Velocidad de búsqueda | 0.040 m/s |
| Aproximación | Velocidades cerca de la T | 0.020 y 0.012 m/s |
| Aproximación | Umbral de llegada odométrica | 0.025 m |
| Giro | Distancia LiDAR mínima | 0.30 m |
| Giro | Frente mínimo para autorizar | 0.38 m |
| Giro | Barridos de comprobación | 5 |
| Recuperación | Tolerancia lateral y angular | 0.012 m; 2° |
| Recuperación | Barridos de estabilidad | 5 |
| Seguimiento final | Umbral normal calculado con $M=0.80$ m | 0.495 m |
| Seguimiento final | Umbral de emergencia calculado con $M=0.80$ m | 0.450 m |


