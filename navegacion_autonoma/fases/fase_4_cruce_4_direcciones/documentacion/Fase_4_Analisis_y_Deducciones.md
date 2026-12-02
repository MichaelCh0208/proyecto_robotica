# Fase 4 — Navegación autónoma en un cruce de cuatro direcciones

**Proyecto:** navegación autónoma con TurtleBot3 Burger  
**Plataforma:** Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic  
**Alcance:** reconocer aberturas laterales y continuidad frontal; estimar el centro del cruce; aproximarse; girar a izquierda/derecha o seguir de frente; recuperar el centrado y detenerse ante una pared terminal.

> **Criterio de evidencia.** Las deducciones y parámetros corresponden a los cinco scripts de `fase_4_cruce_4_direcciones/codigo/`, el módulo `control/soporte_integracion/geometria_cruce.py`, el escenario `escenarios_prueba/cruce_cuatro_direcciones.sdf` y las pruebas disponibles en el repositorio. Se distinguen **modelo geométrico**, **criterio implementado**, **prueba aislada** y **datos procedentes de una ejecución posterior**. Un umbral de seguridad no equivale a una demostración universal de ausencia de colisiones.

## Índice

1. [Planteamiento y relación con las fases anteriores](#1-planteamiento-y-relación-con-las-fases-anteriores)
2. [Geometría y convenciones](#2-geometría-y-convenciones)
3. [Detección de las aberturas y continuidad frontal](#3-detección-de-las-aberturas-y-continuidad-frontal)
4. [Deducción del centro longitudinal del cruce](#4-deducción-del-centro-longitudinal-del-cruce)
5. [Aproximación y parada en el centro](#5-aproximación-y-parada-en-el-centro)
6. [Verificaciones de seguridad previas al giro](#6-verificaciones-de-seguridad-previas-al-giro)
7. [Giro de 90 grados o continuación frontal](#7-giro-de-90-grados-o-continuación-frontal)
8. [Entrada y recuperación en el nuevo pasillo](#8-entrada-y-recuperación-en-el-nuevo-pasillo)
9. [Seguimiento y parada frente a la pared final](#9-seguimiento-y-parada-frente-a-la-pared-final)
10. [Integración mediante estados](#10-integración-mediante-estados)
11. [Problemas, decisiones y limitaciones](#11-problemas-decisiones-y-limitaciones)
12. [Resumen de ecuaciones y correspondencia con el código](#12-resumen-de-ecuaciones-y-correspondencia-con-el-código)
13. [Resultados experimentales, tablas y gráficas](#13-resultados-experimentales-tablas-y-gráficas)

---

## 1. Planteamiento y relación con las fases anteriores

### 1.1. ¿Qué cambia al llegar a un cruce de cuatro direcciones?

La fase 1 resolvió el seguimiento entre paredes; la fase 2, el giro en L; y la fase 3, la detección de dos aberturas laterales en una T **cerrada al frente**. En la fase 4 también aparecen aberturas a izquierda y derecha, pero el camino **continúa hacia adelante**. Por ello, ya no es válido estimar el centro mediante la pared frontal próxima, como en la fase 3.

El problema se divide en cinco etapas: reconocer ambas aberturas, comprobar que pertenecen al mismo cruce, estimar su centro usando el ancho del pasillo de entrada, llegar sin perder el rumbo y ejecutar la maniobra seleccionada. Posteriormente se recuperan las referencias geométricas del pasillo de salida.

**Alcance de la fase:** los comandos permiten seleccionar `izquierda`, `derecha` o `frente`. La decisión autónoma entre alternativas mediante DFS pertenece a una etapa posterior; aquí se ensaya la ejecución de cada alternativa.

### 1.2. ¿Seguimos utilizando el controlador de la fase 1?

**Sí.** La fase 4 no reemplaza el control de seguimiento recto. Conserva su principio: mientras el LiDAR dispone de dos paredes laterales válidas, el robot utiliza el error de centrado y el error angular para corregir su trayectoria. Lo nuevo es **la detección de un cruce y la posibilidad de perder esas paredes durante la aproximación**.

Por tanto, diferenciamos estos momentos:

| Momento | Referencia que utiliza el robot | Objetivo |
|---|---|---|
| Pasillo inicial (`BUSCAR_CRUCE`) | Dos paredes laterales y rumbo odométrico de entrada | Mantener el centrado mientras detecta ambos bordes. |
| Cruce confirmado | Bordes laterales, ancho congelado y odometría | Estimar y fijar el centro longitudinal del cruce. |
| Aproximación con dos paredes (`APROXIMAR`) | Error lateral medido con LiDAR y rumbo odométrico | Seguir corrigiendo el centrado mientras avanza hacia la meta. |
| Aproximación sin dos paredes (`APROXIMAR`) | Referencia lateral y rumbo odométricos congelados | Completar un avance limitado sin utilizar bordes de la intersección como paredes confiables. |
| Nuevo pasillo | Paredes nuevamente verificadas | Recuperar el control lateral y angular para continuar el recorrido. |

Esta continuidad con la fase 1 se refiere al **principio de control**, no a que se invoque literalmente el mismo nodo. Los scripts de la fase 4 implementan sus propias comprobaciones y transiciones entre estados.

### 1.3. Desarrollo incremental

La organización del código refleja el orden seguido: diagnóstico pasivo → aproximación → giro → recuperación → seguimiento final. Una prueba satisfactoria de detección no constituye, por sí sola, una prueba satisfactoria de giro o seguimiento completo.

## 2. Geometría y convenciones


![Construcción analítica del centro del cruce](imagenes/cruce_de_cuatro_direcciones_odometria.png)

### 2.1. Referencia longitudinal y lateral

Definimos el rumbo de entrada $\psi_{\mathrm{ref}}$, obtenido de la odometría mientras el robot conserva referencias laterales. A partir de él construimos dos vectores unitarios:

$$
\mathbf u=(\cos\psi_{\mathrm{ref}},\sin\psi_{\mathrm{ref}}),
\qquad
\mathbf n=(-\sin\psi_{\mathrm{ref}},\cos\psi_{\mathrm{ref}}).
$$

Para una posición odométrica $P=(x,y)$ usamos las coordenadas proyectadas:

$$
\boxed{s(P)=P\cdot\mathbf u},\qquad
\boxed{l(P)=P\cdot\mathbf n}.
$$

Aquí $s$ mide la **coordenada longitudinal** en el rumbo de entrada y $l$ la **coordenada lateral**. Son proyecciones de una posición odométrica: sus valores individuales dependen del origen, pero las diferencias entre posiciones no.

Para dos posiciones $P_1$ y $P_2$:

$$
\boxed{\Delta s=(P_2-P_1)\cdot\mathbf u},\qquad
\boxed{\Delta l=(P_2-P_1)\cdot\mathbf n}.
$$

Esto es útil si el pasillo está girado respecto a los ejes $x,y$ de la odometría: avanzar por el pasillo puede cambiar simultáneamente ambas coordenadas, pero $\Delta s$ sigue midiendo el avance **en la dirección del pasillo** y $\Delta l$ su desplazamiento transversal.

**Convención geométrica:** $\mathbf n$ apunta hacia la *izquierda* del rumbo de entrada. Por ello, una $\Delta l>0$ indica desplazamiento hacia ese lado. No se debe confundir esta coordenada con el error de centrado $e_y$ utilizado en el controlador, cuyo signo positivo representa desplazamiento del robot hacia la **derecha**. Para calcular un error es necesario comparar la posición con la referencia central del pasillo y respetar su convención de signos.

**¿Por qué introducimos este sistema?** En la T, la pared frontal cercana ayudaba a localizar el centro de la intersección. En un cruce de cuatro direcciones el pasillo **continúa hacia adelante**, por lo que no disponemos de ese límite frontal próximo. Necesitamos comparar las posiciones odométricas de los bordes laterales y medir cuánto avanza el robot desde ellas. Las proyecciones hacen posible esa comparación sin exigir que el pasillo esté alineado con el eje global $x$.

La odometría proporciona un marco local para comparar observaciones sucesivas; no es una posición absoluta exacta y puede acumular deriva.

### 2.2. Ancho antes de la intersección

Mientras las dos paredes del pasillo inicial son visibles, se estiman distancias perpendiculares $d_I$ y $d_D$:

$$
\boxed{\widehat M=d_I+d_D},\qquad
\boxed{e_y=\frac{d_I-d_D}{2}}.
$$

El módulo obtiene las distancias a partir de medianas de rayos válidos y comprueba su dispersión. Se reúnen **cinco mediciones de ancho** antes del primer indicio de abertura y se congela su mediana al detectar la transición. No debe recalcularse el ancho utilizando rayos que ya atraviesan las aberturas.

El signo del error lateral conserva nuestra convención: $e_y>0$ indica que el robot está desplazado hacia su **derecha**, respecto a la dirección de avance.

## 3. Detección de las aberturas y continuidad frontal

### 3.1. ¿Qué mediciones identifican una abertura?

Utilizamos `borde_proximo()` del módulo `geometria_cruce.py`. Para cada lado se compara un rayo observado $r$ con la distancia que mediría si la pared original continuara recta:

$$
\boxed{r_{\mathrm{esperado}}=\frac{d_{\mathrm{pared}}}{|\sin\alpha|}}.
$$

Una lectura finita mayor que $r_{\mathrm{esperado}}+0.20\,\mathrm m$, o un retorno infinito admisible, se clasifica como **abierta** (`A`). Una lectura dentro de $0.12\,\mathrm m$ de la predicción se clasifica como **compatible con pared** (`P`); las demás quedan indeterminadas.

En esta implementación, el detector necesita una **racha de al menos cuatro rayos abiertos** y, cerca de su extremo, un rayo compatible con pared. No selecciona cualquier lectura larga como esquina. La localización depende de la transición `A → P`, de la orientación del sector y de las hipótesis del modelo rectilíneo.

### 3.2. ¿Cómo localizamos el borde cercano?

Se seleccionan dos rayos que delimitan la transición: el último de la racha abierta y un rayo posterior compatible, dentro de un pequeño intervalo de búsqueda. Su ángulo medio aproxima la dirección del extremo:

$$
\boxed{\widehat\alpha_b=\frac{\alpha_A+\alpha_P}{2}}.
$$

Si $d_{\mathrm{pared}}$ es la distancia perpendicular a la pared, la distancia longitudinal **desde el LiDAR** al extremo se estima mediante:

$$
\boxed{\widehat b=\frac{d_{\mathrm{pared}}}{|\tan\widehat\alpha_b|}}.
$$

Se aplica el procedimiento a izquierda y derecha, obteniendo $\widehat b_I$ y $\widehat b_D$. Estos valores describen **dónde empieza** cada abertura; **no** son los centros del cruce. La estimación se rechaza si cae fuera del intervalo longitudinal permitido por la función.

### 3.3. ¿Por qué se exige detectar ambos bordes?

Un solo borde lateral podría indicar una esquina en L, una entrada parcial o una geometría distinta. Para reconocer un cruce necesitamos dos estimaciones longitudinales comparables, expresadas en **un mismo marco odométrico**.

Si el robot se ha desplazado entre dos barridos, restar directamente las distancias locales $b_I$ y $b_D$ podría comparar observaciones tomadas desde posiciones distintas. Por eso transformamos cada extremo a una coordenada proyectada sobre $\mathbf u$ y comprobamos que ambos bordes estén alineados.

### 3.4. ¿Cómo distinguimos un cruce de una T?


![Construcción analítica del centro del cruce](imagenes/distinguir_un_cruce_de_una_T.png)


Además de confirmar ambos bordes, **el frente debe permanecer abierto por lo menos un metro más allá del centro estimado**. La comprobación implementada utiliza:

$$
\boxed{f>s_{\mathrm{centro}}-s_{\mathrm{robot}}+1.0\,\mathrm m}.
$$

Si no hay retorno dentro del alcance y el detector interpreta correctamente la lectura como frente abierto, puede aceptarse $f=\infty$. La condición no prueba que todo el pasillo frontal esté despejado: verifica continuidad bajo las observaciones disponibles. En una T, una pared frontal cercana impediría satisfacer esta guarda.

## 4. Deducción del centro longitudinal del cruce

### 4.1. Borde de abertura, ancho y centro: tres magnitudes diferentes

En la T usamos el límite de la pared frontal para encontrar el centro de cada abertura. **En el cruce no existe esa referencia frontal próxima.** En su lugar utilizamos el ancho del pasillo inicial, $M$, como estimación de la dimensión longitudinal de la zona transversal.

Sean $B_I$ y $B_D$ las posiciones odométricas proyectadas de los **bordes próximos** de las aberturas izquierda y derecha. Si ambas forman un cruce aproximadamente ortogonal y de ancho compatible con el pasillo de entrada, sus centros longitudinales son:

$$
C_I=B_I+\frac{M}{2},\qquad
C_D=B_D+\frac{M}{2}.
$$

No basta calcular $M/2$ porque representa **la mitad de la abertura medida desde el borde**, no la posición del centro medida en el sistema odométrico.

### 4.2. Compatibilidad y estimación compartida

Primero comprobamos:

$$
\boxed{|B_I-B_D|\leq0.08\,\mathrm m}.
$$

Se almacenan las últimas cinco estimaciones de cada borde y se calcula su mediana. Además se exige que la amplitud de esas ventanas no supere $0.05\,\mathrm m$ por lado. Así se evita basar una decisión en una esquina detectada por casualidad.

La estimación longitudinal común es:

$$
\boxed{s_{\mathrm{centro}}=\frac{B_I+B_D}{2}+\frac{M}{2}}.
$$

La deducción puede leerse en dos pasos: el promedio de $B_I$ y $B_D$ aproxima el **comienzo longitudinal compartido** del cruce; sumar $M/2$ lleva al **centro** de la zona de intersección. El código necesita, además, **cinco confirmaciones consecutivas** de estabilidad y continuidad frontal antes de fijar el objetivo.

### 4.3. Por qué la odometría es necesaria en este punto

En la fase 3, la distancia a la pared frontal cerraba geométricamente la abertura. **En la fase 4, la pared frontal cercana ya no existe como referencia**, aunque seguimos utilizando el LiDAR para detectar los **bordes laterales** y verificar que el frente continúa abierto. Cada distancia local desde el sensor a un borde cambia cuando avanza el robot; por eso es necesario expresar las observaciones sucesivas en una referencia longitudinal común, fija respecto a la odometría.

El código proyecta la posición del borde mediante la pose odométrica y un desplazamiento longitudinal provisional del sensor:

$$
\boxed{x_{\mathrm{offset}}=-0.035\,\mathrm m}.
$$

Este parámetro es una compensación experimental de referencia, no una calibración certificada. Al registrar los bordes en la misma dirección $\psi_{\mathrm{ref}}$, se pueden acumular varias mediciones y congelar una meta estable.

## 5. Aproximación y parada en el centro

**Relación con las fases anteriores.** La estimación de la meta cambia respecto a la T porque ya no existe una pared frontal cercana; **el mecanismo de corrección del movimiento no cambia por completo**. Mientras las paredes laterales se conservan, el robot continúa corrigiendo su trayectoria con LiDAR y rumbo odométrico. Cuando desaparecen al atravesar la abertura, pasa a una referencia odométrica temporal para completar el tramo hasta la meta.

### 5.1. ¿Cómo convertimos el centro en una meta fija?

Cuando se confirma el cruce, se conserva $s_{\mathrm{centro}}$ en coordenada longitudinal odométrica. El robot ya no persigue una sucesión de distancias LiDAR fluctuantes; avanza hacia una **meta longitudinal congelada**.

La distancia restante se obtiene como:

$$
\boxed{s_{\mathrm{restante}}=s_{\mathrm{centro}}-s(P_{\mathrm{actual}})}.
$$

Es la componente del desplazamiento pendiente sobre el eje de entrada, no la norma euclidiana entre dos posiciones. Aunque el robot esté levemente desplazado lateralmente, la proyección sigue mostrando cuánto le falta **longitudinalmente**.

### 5.2. Condiciones para fijar y alcanzar la meta

Antes de fijarla, el centro detectado debe encontrarse entre $0.35$ y $1.70\,\mathrm m$ por delante del robot; además, el error lateral de percepción debe satisfacer $|e_y|\leq0.025\,\mathrm m$. Si aún no está centrado, se mantiene detenido y se informa la condición.

Durante `APROXIMAR`, la meta longitudinal ya está congelada, **pero el robot no abandona el control lateral de la fase 1 mientras dispone de dos paredes confiables**. El código selecciona entre dos estimaciones del error lateral:

- **Con dos paredes:** emplea la medición lateral actual del LiDAR, $e_y=(d_I-d_D)/2$. Así mantiene la corrección basada en paredes durante la aproximación.
- **Sin ambas paredes:** utiliza una referencia lateral previamente establecida y la coordenada odométrica proyectada. El error temporal es $e_{y,\mathrm{odom}}=l_{\mathrm{centro,ref}}-l(P)$, donde $l_{\mathrm{centro,ref}}$ fue fijada a partir de la referencia inicial. Esta opción evita interpretar el borde abierto del cruce como una pared longitudinal.

En los dos casos el controlador también utiliza el error de rumbo odométrico $e_\psi=\operatorname{wrap}(\psi-\psi_{\mathrm{ref}})$ y calcula:

$$
\boxed{\omega=\operatorname{sat}(2.0e-1.3e_\psi,-0.20,+0.20)}
$$

Aquí $e$ representa **el error lateral seleccionado**, $e_y$ o $e_{y,\mathrm{odom}}$, según la disponibilidad de las paredes. La fórmula expresa el criterio programado para buscar el cruce y aproximarse a la meta; los límites y pequeñas zonas muertas también se aplican en el código. Este control conserva la idea anterior de corregir simultáneamente posición lateral y orientación, pero **no equivale a ejecutar de nuevo el nodo de la fase 1**.

Si las dos referencias laterales desaparecen, el robot puede continuar usando la odometría **como máximo $0.60\,\mathrm m$ desde su pérdida**. Esta limitación reconoce que la odometría acumula incertidumbre y no debe sustituir indefinidamente a las mediciones de paredes.

Se solicita la parada cuando:

$$
\boxed{s_{\mathrm{restante}}\leq0.025\,\mathrm m}.
$$

Este es un **criterio longitudinal basado en odometría**, no una garantía de error físico absoluto de 2.5 cm.

### 5.3. Velocidades

| Etapa | Velocidad programada | Interpretación |
|---|---:|---|
| Búsqueda del cruce | $0.040\,\mathrm{m/s}$ | Avance mientras se localizan los bordes. |
| Aproximación | $0.020\,\mathrm{m/s}$ | Movimiento hacia la meta congelada. |
| Aproximación final | $0.012\,\mathrm{m/s}$ | Se utiliza cuando faltan $0.16\,\mathrm m$ o menos. |

La velocidad angular durante la búsqueda y aproximación se limita a $0.20\,\mathrm{rad/s}$; el controlador combina el error lateral disponible y el rumbo odométrico, según se dedujo en la sección 5.2. Se mantiene una guarda frontal de $0.35\,\mathrm m$ y un umbral general para obstáculos cercanos de $0.20\,\mathrm m$.

## 6. Verificaciones de seguridad previas al giro

### 6.1. Llegar a la meta no basta


La secuencia incluye `PARADA_CENTRO` y `COMPROBAR_GIRO`. En la primera etapa, el robot ordena velocidad cero y espera $0.8\ \mathrm{s}$ para verificar su posición y reposo.

Antes de iniciar la rotación, se exigen cinco **barridos nuevos** de LiDAR que confirmen las condiciones de seguridad.

| Comprobación | Criterio implementado | Interpretación |
|---|---|---|
| Distancia longitudinal residual | $\lvert s_{\mathrm{restante}}\rvert\leq0.045\ \mathrm{m}$ | El robot debe encontrarse a 4.5 cm o menos del centro longitudinal estimado. |
| Error lateral odométrico | $\lvert e_{\perp}\rvert\leq0.065\ \mathrm{m}$ | El desplazamiento lateral respecto a la referencia inicial no debe superar 6.5 cm. |
| Rumbo previo | $\lvert\operatorname{wrap}(\psi-\psi_{\mathrm{ref}})\rvert\leq8^\circ$ | El robot debe conservar una orientación aproximadamente alineada con el pasillo de entrada. |
| Reposo lineal | $\lvert v_{\mathrm{odom}}\rvert\leq0.005\ \mathrm{m/s}$ | El robot debe haber dejado prácticamente de trasladarse. |
| Reposo angular | $\lvert\omega_{\mathrm{odom}}\rvert\leq0.020\ \mathrm{rad/s}$ | El robot debe haber dejado prácticamente de rotar. |
| Distancia mínima LiDAR | $d_{\min}\geq0.30\ \mathrm{m}$ | Las mediciones consideradas deben confirmar una separación mínima de 30 cm respecto a los obstáculos. |
| Persistencia | Cinco barridos nuevos | Las condiciones favorables deben mantenerse durante cinco observaciones nuevas del LiDAR. |


Los datos LiDAR y odométricos también deben estar actualizados; se comprueba que no exista otro publicador de `/cmd_vel`. En esta versión del giro la reserva de $0.30\,\mathrm m$ procede del LiDAR, **no** de una prueba completa de colisión contra un mapa de polígonos.

### 6.2. ¿Por qué el control sigue supervisando durante la rotación?

La autorización inicial solo representa una condición favorable **en ese momento**. Durante la maniobra siguen aplicándose las comprobaciones de datos y proximidad, además de límites de traslación inadvertida y ángulo acumulado.

Se detiene la ejecución ante una traslación odométrica superior a $0.045\,\mathrm m$, un progreso angular superior a $105^\circ$, un giro en sentido opuesto mayor que $3^\circ$ o un tiempo de giro superior a $15\,\mathrm s$.

## 7. Giro de 90 grados o continuación frontal

### 7.1. Giro in situ

En el modelo cinemático diferencial:

$$
\dot x=v\cos\psi,\qquad \dot y=v\sin\psi,\qquad \dot\psi=\omega.
$$

Para un giro in situ se ordena $v=0$; así, idealmente el robot cambia orientación sin desplazarse. Definimos el sentido $\sigma=+1$ para izquierda y $\sigma=-1$ para derecha, y el progreso:

$$
\boxed{p=\sigma\operatorname{wrap}(\psi-\psi_0)}.
$$

El objetivo es $p=\pi/2$. La función `wrap` evita interpretar erróneamente un cruce del límite angular $-\pi/\pi$ como una vuelta en sentido contrario.

### 7.2. Velocidad angular y parada posterior

El controlador utiliza $|\omega|=0.30\,\mathrm{rad/s}$ mientras faltan más de $15^\circ$ y $0.10\,\mathrm{rad/s}$ cerca del objetivo. Cuando el progreso queda a $1^\circ$ o menos de $90^\circ$, ordena parar.

Tras $0.8\,\mathrm s$ de reposo, comprueba que el error odométrico de giro no supere $5^\circ$ y que no haya aparecido traslación excesiva. Estos límites se refieren a **odometría**, no necesariamente al ángulo físico exacto mostrado por Gazebo.

### 7.3. La opción `frente` no equivale a girar cero grados y continuar automáticamente

En `giro_cruce_cuatro_direcciones.py`, `--direccion frente` provoca la detención **en el centro**, sin giro ni avance posterior. La continuación por el pasillo frontal se encuentra implementada en las clases posteriores de recuperación y seguimiento. Conviene aclararlo al ejecutar pruebas por etapas.

## 8. Entrada y recuperación en el nuevo pasillo

### 8.1. ¿Por qué hay una entrada odométrica?

Después de girar, las lecturas laterales pueden corresponder todavía a bordes del cruce. No es correcto aplicar inmediatamente el centrado bilateral como si el robot ya estuviera dentro de un pasillo recto. Por eso `ENTRAR_RAMAL` mantiene el rumbo odométrico y avanza hasta encontrar dos paredes compatibles.

La entrada usa $v=0.013\,\mathrm{m/s}$ y una corrección angular acotada:

$$
\boxed{\omega=\operatorname{sat}(-1.5e_\psi-0.9e_\perp,-0.10,+0.10)}.
$$

El máximo recorrido sin confirmar paredes es $0.78\,\mathrm m$. El rumbo de las nuevas paredes se estima a partir de **cinco observaciones** y se rechaza si difiere del rumbo odométrico de entrada más de $8^\circ$.

### 8.2. Recuperación con una y dos paredes

Con solo la pared derecha confiable, se calcula:

$$
\boxed{e_y^{(1)}=\frac{M_{\mathrm{ref}}}{2}-d_D}.
$$

Cuando se acumulan cinco pares de paredes compatibles, se utilizan sus medianas para calcular:

$$
\boxed{e_y^{(2)}=\frac{\operatorname{mediana}(d_I)-\operatorname{mediana}(d_D)}{2}}.
$$

Se reutiliza la ley de control de centrado de las fases anteriores y se limita la velocidad angular a $0.20\,\mathrm{rad/s}$ en esta etapa. La velocidad lineal de recuperación es $0.025\,\mathrm{m/s}$ y se reduce a $0.013\,\mathrm{m/s}$ ante discrepancias angulares moderadas.

### 8.3. ¿Cuándo declaramos recuperado el centrado?

El controlador exige conjuntamente $|e_y|\leq0.012\,\mathrm m$, $|e_\theta|\leq2^\circ$, concordancia LiDAR–odometría dentro de $5^\circ$, **cinco barridos estables** y al menos $0.15\,\mathrm m$ de avance tras confirmar paredes nuevas. El tramo completo de entrada y recuperación tiene límites de $1.08\,\mathrm m$ y $85\,\mathrm s$.

**Protección adicional de esta versión:** si se pierde la referencia de pared derecha durante la recuperación, el robot **se detiene** en `PAUSA_REFERENCIA_RECUP` y solo reanuda tras tres barridos nuevos compatibles, reposo real y una pausa de duración limitada. No continúa avanzando indefinidamente a ciegas. Esta medida pertenece al código de la fase 4 y debe permanecer explícita en la documentación.

### 8.4. Seguir de frente

La opción `frente` no realiza un giro de 90°. Las clases posteriores reutilizan la misma lógica de entrada, confirmación de paredes y recuperación, con el rumbo longitudinal original conservado.

## 9. Seguimiento y parada frente a la pared final

### 9.1. Seguimiento después de recuperar paredes

El script `seguimiento_final_cruce_cuatro_direcciones.py` añade `SEGUIR_RAMAL`. Después de recuperar el centrado continúa con $0.040\,\mathrm{m/s}$, reduciendo la velocidad a $0.025$ y $0.015\,\mathrm{m/s}$ al aproximarse al frente. Mantiene las comprobaciones de coherencia lateral y angular, obstáculos próximos y límites de tiempo y distancia.

### 9.2. Umbrales normal y de emergencia

Se calculan con el ancho del pasillo de salida $M_{\mathrm{ref}}$ y la compensación longitudinal provisional $x_{\mathrm{offset}}=-0.035\,\mathrm m$:

$$
\boxed{d_{\mathrm{normal}}=\frac{M_{\mathrm{ref}}}{2}-x_{\mathrm{offset}}+0.060},
$$

$$
\boxed{d_{\mathrm{emergencia}}=\frac{M_{\mathrm{ref}}}{2}-x_{\mathrm{offset}}+0.015}.
$$

La parada normal se basa en la **mediana de cinco barridos frontales finitos nuevos**. Una lectura actual que cumpla el umbral de emergencia puede detener inmediatamente el robot. En ambos casos se comprueba después el reposo; los umbrales **no** equivalen a una distancia física final ya medida.

## 10. Integración mediante estados

### 10.1. Etapas implementadas

Los cinco scripts tienen una organización incremental: cada etapa posterior hereda el comportamiento previo y añade sus propios estados.

```text
ESPERA → BUSCAR_CRUCE → APROXIMAR → PARADA_CENTRO
                                          ↓
                                  COMPROBAR_GIRO
                                          ↓
                          GIRANDO (izquierda/derecha)
                                          ↓
                                   PARADA_POST_GIRO
                                          ↓
                                    ENTRAR_RAMAL
                                          ↓
                                     RECUPERACION
                          ↔ PAUSA_REFERENCIA_RECUP
                                          ↓
                                  PARADA_RECUPERACION
                                          ↓
                                     SEGUIR_RAMAL
                                          ↓
                                    PARADA_FINAL
```

En `frente`, se omite la rotación pero se mantiene la necesidad de confirmar referencias antes del seguimiento. Un estado `FALLO` puede interrumpir el movimiento cuando se vulneran guardas de seguridad.

### 10.2. Diferencia entre los ensayos

| Script | Hasta dónde llega | Qué no demuestra por sí solo |
|---|---|---|
| `diagnostico_cruce_cuatro_direcciones.py` | Clasifica el cruce y registra geometría | Que el robot haya recorrido la intersección. |
| `aproximacion_cruce_cuatro_direcciones.py` | Llega al centro estimado y para | Que el giro sea exitoso. |
| `giro_cruce_cuatro_direcciones.py` | Comprueba y ejecuta el giro o se detiene para `frente` | Que el nuevo pasillo haya quedado centrado. |
| `recuperacion_cruce_cuatro_direcciones.py` | Entra y recupera referencias laterales | Que haya alcanzado la pared final. |
| `seguimiento_final_cruce_cuatro_direcciones.py` | Añade continuación y parada frontal | Que toda prueba histórica de fases anteriores fuera simultánea. |

## 11. Problemas, decisiones y limitaciones

| Problema o riesgo | Decisión de diseño | Alcance de la solución |
|---|---|---|
| La T y el cruce presentan aberturas a ambos lados | Exigir continuidad frontal más allá del centro | La ausencia de retorno no revela todo el espacio exterior al alcance. |
| Los bordes se miden mientras el robot avanza | Proyectar al mismo marco odométrico | La precisión depende de odometría y compensación del LiDAR. |
| Las dos aberturas podrían no estar alineadas | Comparar bordes y exigir estabilidad temporal | La tolerancia de $0.08\,\mathrm m$ es experimental. |
| El ancho medido deja de ser fiable al abrirse las paredes | Congelar la mediana anterior a la abertura | Puede conservar sesgo de calibración. |
| El centro estimado fluctúa entre barridos | Congelar una meta longitudinal | Una meta fija puede conservar error inicial. |
| Durante la aproximación desaparecen las paredes originales | Reutilizar el centrado por dos paredes cuando son confiables; cambiar a referencia odométrica lateral cuando dejan de serlo | El avance sin paredes se restringe a $0.60\,\mathrm m$ y no equivale a un nuevo mapa. |
| El giro podría comenzar descentrado | Verificar pose, reposo y reserva LiDAR | No constituye análisis continuo del volumen barrido. |
| El nuevo pasillo tarda en ofrecer paredes estables | Entrada odométrica limitada y validación de paredes | Existen límites de distancia y tiempo. |
| Puede perderse la pared derecha durante recuperación | Parar y exigir reconfirmación de referencias | Reduce riesgo; no suprime ruido ni incertidumbre. |
| `frente` no implica rotación | Mantener rumbo y aplicar recuperación/seguimiento posterior | El script de giro aislado solo se detiene en el centro. |
| Los README históricos conservan rutas antiguas | Emplear rutas actuales de `fases/fase_4_cruce_4_direcciones/` | No ejecutar literalmente instrucciones sin verificar dependencias. |

## 12. Resumen de ecuaciones y correspondencia con el código


### 12.1. Ecuaciones principales

| Nº   | Ecuación                                                                        | Uso                                                                               |
| ---- | ------------------------------------------------------------------------------- | --------------------------------------------------------------------------------- |
| (1)  | $\widehat M=d_I+d_D$                                                            | Calibración del ancho antes del cruce.                                            |
| (2)  | $e_y=\dfrac{d_I-d_D}{2}$                                                        | Error lateral respecto al rumbo actual.                                           |
| (3)  | $r_{\mathrm{esperado}}=\dfrac{d_{\mathrm{pared}}}{\lvert\sin\alpha\rvert}$      | Distancia esperada del LiDAR a una pared lateral continua.                        |
| (4)  | $\widehat b=\dfrac{d_{\mathrm{pared}}}{\rvert \tan\widehat\alpha_b \rvert}$     | Estimación longitudinal del borde de una abertura.                                |
| (5)  | $s(P)=P\cdot(\cos\psi_{\mathrm{ref}},\sin\psi_{\mathrm{ref}})$                  | Coordenada longitudinal odométrica.                                               |
| (6)  | $\lvert B_I-B_D\rvert$                                                          | Diferencia entre las posiciones longitudinales de los bordes izquierdo y derecho. |
| (7)  | $s_{\mathrm{centro}}=\dfrac{B_I+B_D}{2}+\dfrac{M}{2}$                           | Centro longitudinal estimado del cruce.                                           |
| (8)  | $f>s_{\mathrm{centro}}-s_{\mathrm{robot}}+1.0$                                  | Comprobación de continuidad frontal adicional.                                    |
| (9)  | $s_{\mathrm{restante}}=s_{\mathrm{centro}}-s(P)$                                | Distancia longitudinal pendiente.                                                 |
| (10) | $p=\sigma\operatorname{wrap}(\psi-\psi_0)$                                      | Progreso angular del giro.                                                        |
| (11) | $e_y^{(1)}=\dfrac{M_{\mathrm{ref}}}{2}-d_D$                                     | Recuperación lateral utilizando la pared derecha.                                 |
| (12) | $e_y^{(2)}=\dfrac{\operatorname{mediana}(d_I)-\operatorname{mediana}(d_D)}{2}$  | Recuperación bilateral.                                                           |
| (13) | $d_{\mathrm{normal}}=\dfrac{M_{\mathrm{ref}}}{2}-x_{\mathrm{offset}}+0.060$     | Umbral de parada frontal filtrada.                                                |
| (14) | $d_{\mathrm{emergencia}}=\dfrac{M_{\mathrm{ref}}}{2}-x_{\mathrm{offset}}+0.015$ | Umbral de parada frontal inmediata.                                               |


### 12.2. Ubicación de los archivos

| Ruta relativa a `fase_4_cruce_4_direcciones/` | Responsabilidad |
|---|---|
| `codigo/diagnostico_cruce_cuatro_direcciones.py` | Percepción del cruce, confirmación y CSV. |
| `codigo/aproximacion_cruce_cuatro_direcciones.py` | Búsqueda, objetivo y parada longitudinal. |
| `codigo/giro_cruce_cuatro_direcciones.py` | Autorización y giro. |
| `codigo/recuperacion_cruce_cuatro_direcciones.py` | Entrada, referencias y recuperación. |
| `codigo/seguimiento_final_cruce_cuatro_direcciones.py` | Seguimiento y parada frontal. |
| `tests/test_geometria_cruce.py` | Pruebas sintéticas de geometría. |
| `../../control/soporte_integracion/geometria_cruce.py` | Funciones geométricas compartidas utilizadas por la fase. |

## 13. Resultados experimentales, tablas y gráficas

### 13.1. Qué evidencia está disponible

En el ZIP revisado **no aparece una colección independiente de CSV históricos para cada ensayo aislado de la fase 4**. Sí aparece un CSV en `navegacion_autonoma/control/resultados_intersecciones/` denominado `aproximacion_cruce_movimiento_20261201_153937.csv`. Su contenido **incluye estados de retorno y giro de 180° de una versión posterior**, por lo que no se presenta como validación completa y exclusiva de la fase 4.

La tabla siguiente separa hechos comprobables en código de aquello que necesita una ejecución propia documentada:

| Capacidad | Evidencia del repositorio | Lectura responsable |
|---|---|---|
| Clasificar bordes izquierdo y derecho | Algoritmo de transición y confirmación | Funcionalidad implementada. |
| Comprobar continuidad frontal | Guarda de un metro adicional | Funcionalidad implementada; requiere medición válida. |
| Calcular centro y congelar meta | Proyección odométrica y medianas | Fórmula implementada; no es medida física exacta. |
| Detenerse antes de maniobra | Umbral longitudinal y reposo | Condición programada. |
| Girar izquierda/derecha | Ley angular de dos velocidades | Implementado; error físico debe medirse por separado. |
| Continuar de frente | Ruta sin giro en controladores posteriores | Implementado por etapas. |
| Recuperar referencias tras cruce | Estados y comprobaciones de paredes | Funcionalidad implementada; pendiente de cotejar con log aislado. |
| Llegar hasta la pared terminal | Seguimiento y doble umbral frontal | Funcionalidad implementada; requiere log de ejecución completa. |


### 13.2. Gráfica de criterios: velocidad de aproximación

![Perfil programado de velocidad de aproximación](imagenes/02_perfil_aproximacion_analitico.png)

**Naturaleza del gráfico:** representa los tres valores nominales implementados, no velocidades medidas en Gazebo.






