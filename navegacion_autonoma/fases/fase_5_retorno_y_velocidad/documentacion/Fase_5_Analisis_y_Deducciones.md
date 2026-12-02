# Fase 5 — Retorno al cruce y adaptación de velocidad

> **Proyecto:** navegación autónoma del TurtleBot3 Burger (ROS 2 Jazzy / Gazebo Harmonic).  
> **Fuente:** código y CSV incluidos en `proyecto_robotica(8).zip`, revisados el 2 de diciembre de 2026.  
> **Alcance:** deducciones y parámetros implementados; las conclusiones experimentales se limitan al registro disponible. No se modificaron los controladores.

## Índice

1. [Planteamiento y relación con las fases anteriores](#1-planteamiento-y-relación-con-las-fases-anteriores)
2. [Geometría y convenciones del retorno](#2-geometría-y-convenciones-del-retorno)
3. [Velocidad adaptativa en un pasillo confiable](#3-velocidad-adaptativa-en-un-pasillo-confiable)
4. [Llegada a la pared terminal](#4-llegada-a-la-pared-terminal)
5. [Deducción y control del giro de 180 grados](#5-deducción-y-control-del-giro-de-180-grados)
6. [Detección del cruce durante el regreso](#6-detección-del-cruce-durante-el-regreso)
7. [Aproximación y parada en el centro de regreso](#7-aproximación-y-parada-en-el-centro-de-regreso)
8. [Optimización de la aproximación mediante velocidad](#8-optimización-de-la-aproximación-mediante-velocidad)
9. [Verificaciones de seguridad](#9-verificaciones-de-seguridad)
10. [Integración por estados y ensayos](#10-integración-por-estados-y-ensayos)
11. [Problemas, decisiones y limitaciones](#11-problemas-decisiones-y-limitaciones)
12. [Resumen de ecuaciones y archivos](#12-resumen-de-ecuaciones-y-archivos)
13. [Resultados experimentales y gráficas](#13-resultados-experimentales-y-gráficas)

---

## 1. Planteamiento y relación con las fases anteriores

### 1.1. ¿Qué añade la fase 5?

En la fase 4, el robot detectó un cruce de cuatro direcciones, estimó su centro, eligió un ramal indicado por el operador y avanzó hasta una pared terminal. La **fase 5 incorpora la posibilidad de regresar**: después de detenerse ante esa pared, gira **180°**, recorre el mismo ramal en dirección contraria y vuelve a estimar el centro del cruce. Además, se ensayan velocidades mayores en tramos rectos **solo cuando las referencias laterales lo permiten**.

No se reemplazan los mecanismos validados previamente. Se reutilizan la detección LiDAR de bordes, las proyecciones odométricas, el control lateral/angular, la parada frontal y las guardas de seguridad. La diferencia es que el rumbo del regreso es aproximadamente opuesto al rumbo que tenía el robot antes del giro de 180°.

### 1.2. Desarrollo incremental implementado

| Ensayo | Script | Alcance real |
|---|---|---|
| Velocidad en tramo recto | `ensayo_velocidad_cruce_cuatro_direcciones.py` | Continúa hasta pared terminal con velocidad nominal o rápida condicionada. |
| Fase 5.1 — Giro de retorno | `giro_retorno_180_cruce.py` | Añade giro de 180° después de parar ante la pared, **sin regresar al cruce**. |
| Fase 5.2 — Regreso | `retorno_al_cruce.py` | Regresa, redetecta los bordes y se detiene en el centro; **no elige otro ramal**. |
| Fase 5.3 — Optimización | `retorno_al_cruce_optimizado.py` | Conserva el regreso y modifica el perfil de velocidades durante aproximaciones confiables. |
| Medición pasiva | `tests/diagnostico_tiempo_velocidad.py` | Compara tiempo de simulación, tiempo real y consignas/estimaciones de velocidad. |

**Distinción:** un ensayo sintácticamente válido o un estado programado no es automáticamente una maniobra validada en Gazebo. En el apartado 13 se separan capacidades implementadas y datos observados.

## 2. Geometría y convenciones del retorno

### 2.1. Rumbo de ida y rumbo de regreso

Al llegar al fondo del ramal, el robot tiene una orientación aproximada $\psi_{\mathrm{ida}}$. Tras rotar media vuelta, su nueva dirección esperada satisface:

$$
\boxed{\psi_{\mathrm{retorno}}\approx\operatorname{wrap}(\psi_{\mathrm{ida}}+\pi).}
$$

Se guarda la orientación **odómetrica real al terminar el giro** como referencia $\psi_{\mathrm{retorno}}$ (`yaw_retorno`), en vez de suponer que el giro físico produjo exactamente $180^\circ$.

### 2.2. Proyecciones de avance y desplazamiento lateral

Definimos los vectores unitarios en la nueva dirección de avance:

$$
\boxed{\mathbf u_R=(\cos\psi_{\mathrm{retorno}},\sin\psi_{\mathrm{retorno}})},\qquad
\boxed{\mathbf n_R=(-\sin\psi_{\mathrm{retorno}},\cos\psi_{\mathrm{retorno}})}.
$$

Si $P_0$ es la posición odométrica en la que termina el giro y $P$ la posición actual, entonces:

$$
\boxed{\Delta s_R=(P-P_0)\cdot\mathbf u_R},\qquad
\boxed{\Delta l_R=(P-P_0)\cdot\mathbf n_R}.
$$

La primera componente mide cuánto hemos avanzado **de regreso hacia el cruce**; la segunda indica cuánto nos hemos desviado lateralmente respecto a la trayectoria inicial de retorno. Por ejemplo, aunque durante el regreso disminuya una coordenada global $x$, $\Delta s_R$ sigue siendo positivo si el robot avanza en su dirección de retorno. Este es el mismo razonamiento de la fase 4, aplicado al rumbo opuesto.

El controlador calcula estas diferencias mediante `proyectar(...)` y `lateral(...)`; no supone que el corredor esté alineado con el sistema global $x,y$. La convención del error bilateral LiDAR $e_y=(d_I-d_D)/2$ sigue siendo positiva cuando el robot está a la derecha **de su rumbo actual**.

## 3. Velocidad adaptativa en un pasillo confiable

### 3.1. ¿Por qué no utilizar siempre la velocidad máxima?

En un tramo recto con paredes bien detectadas, el robot puede avanzar más rápidamente. Cerca de una abertura o de la pared terminal debe recuperar una velocidad conservadora: aunque la trayectoria parezca recta, las referencias geométricas pueden desaparecer y las consignas rápidas incrementan el desplazamiento recorrido antes de reaccionar.

El script `ensayo_velocidad_cruce_cuatro_direcciones.py` conserva una velocidad de crucero de $0.040\,\mathrm{m/s}$ y permite $0.060\,\mathrm{m/s}$ únicamente en el estado `SEGUIR_RAMAL`, cuando la opción de ensayo rápido está activada.


### 3.2. Condiciones para habilitar 0.060 m/s

| Condición | Valor de la implementación | Significado |
|---|---|---|
| Dos paredes compatibles | Modo `dos_paredes` | El robot dispone de referencias laterales confiables para calcular su centrado. |
| Error lateral | $\lvert e_y\rvert\leq0.012\ \mathrm{m}$ | El robot debe estar desplazado como máximo 1.2 cm respecto al centro del pasillo. |
| Error angular de pared | $\lvert e_\theta\rvert\leq2^\circ$ | El robot debe mantenerse aproximadamente paralelo a las paredes del pasillo. |
| Discrepancia angular LiDAR–odometría | $\leq3^\circ$ | Las estimaciones de orientación de ambos sensores deben concordar. |
| Distancia frontal | $f>d_{\mathrm{normal}}+0.25\ \mathrm{m}$, o frente sin retorno válido | Debe existir un margen adicional de 25 cm respecto al umbral de parada normal, o no detectarse un obstáculo frontal dentro del alcance válido. |
| Persistencia | 5 barridos nuevos consecutivos | Las condiciones anteriores deben mantenerse durante cinco mediciones consecutivas del LiDAR. |
| Configuración del ensayo | `--velocidad-recta 0.06` | El perfil rápido debe habilitarse explícitamente; el ensayo nominal utiliza 0.040 m/s. |

**Interpretación general:** la velocidad de 0.060 m/s solo se habilita durante el seguimiento del pasillo cuando existen dos paredes confiables, el robot está suficientemente centrado y alineado, las estimaciones angulares concuerdan y existe distancia frontal suficiente.

Todas estas condiciones deben mantenerse durante cinco barridos consecutivos. Si alguna deja de cumplirse, el controlador abandona el perfil rápido y aplica la velocidad correspondiente a las condiciones actuales.

### 3.3. Control lateral mientras avanza

Igual que en la fase 1, se selecciona el error lateral a partir de referencias confiables. Con cinco pares de paredes compatibles:

$$
\boxed{e_y=\frac{\operatorname{mediana}(d_I)-\operatorname{mediana}(d_D)}{2}.}
$$

Si no se ha consolidado el modo bilateral, se emplea la pared derecha:

$$
\boxed{e_y=\frac{M_{\mathrm{ramal}}}{2}-d_D.}
$$

El controlador obtiene la corrección angular de `velocidad_angular(e_y,e_\theta)` y la limita a $|\omega|\le0.20\,\mathrm{rad/s}$. La velocidad rápida **no elimina** esas correcciones.

## 4. Llegada a la pared terminal

La detección de la pared final conserva la lógica de la fase 4: mediana de cinco barridos frontales nuevos para la parada normal y lectura frontal actual para la emergencia.

$$
\boxed{d_{\mathrm{normal}}=\frac{M_{\mathrm{ramal}}}{2}-x_{\mathrm{offset}}+0.060},\qquad
\boxed{d_{\mathrm{emergencia}}=\frac{M_{\mathrm{ramal}}}{2}-x_{\mathrm{offset}}+0.015}.
$$

Para $M_{\mathrm{ramal}}=0.80\,\mathrm m$ y $x_{\mathrm{offset}}=-0.035\,\mathrm m$, se obtienen **0.495 m** y **0.450 m**, respectivamente. Son umbrales calculados, no distancias finales medidas. Conforme se acerca a la pared, el perfil usual baja de $0.040$ a $0.025$ y $0.015\,\mathrm{m/s}$; ante discrepancia angular persistente también existe precaución a $0.013\,\mathrm{m/s}$.

En `PARADA_FINAL_CRUCE` se exige reposo durante al menos $0.8\,\mathrm s$. El nodo de la fase 5.1 intercepta esa finalización para pasar a `COMPROBAR_RETORNO_180`, no para desplazarse todavía hacia atrás.

## 5. Deducción y control del giro de 180 grados

### 5.1. Giro in situ y sentido elegido

Del modelo diferencial ideal:

$$
\dot x=v\cos\psi,\qquad\dot y=v\sin\psi,\qquad\dot\psi=\omega.
$$

Ordenamos $v=0$ y deseamos una variación angular de media vuelta. Definimos $\sigma=+1$ para izquierda y $\sigma=-1$ para derecha; el objetivo del progreso positivo es $\pi$ radianes.

### 5.2. Por qué no basta `wrap(yaw_actual - yaw_inicial)`


![Perfil teórico de aproximación](imagenes/acumulacion_angular_sin_saltos.png)


El giro de 90° de la fase anterior podía medirse como $p=\sigma\operatorname{wrap}(\psi-\psi_0)$. Para **180°**, esa representación es delicada: exactamente en la frontera $\pm\pi$, el ángulo normalizado puede cambiar de signo y perder la continuidad del progreso.

En esta fase, el código conserva la lectura previa $\psi_{k-1}$ y calcula incrementos pequeños:

$$
\boxed{\delta\psi_k=\operatorname{wrap}(\psi_k-\psi_{k-1})},
\qquad
\boxed{A_k=\sum_{j=1}^{k}\delta\psi_j},
\qquad
\boxed{p_k=\sigma A_k}.
$$

Así, un giro hacia la derecha acumula ángulos negativos en $A_k$, pero su progreso dirigido $p_k$ es positivo. Este método mantiene el conteo a través del salto de $+\pi$ a $-\pi$, siempre que los incrementos individuales sean suficientemente pequeños. Se rechaza un salto por muestra superior a $30^\circ$.

### 5.3. Ley angular y finalización

El error angular pendiente es:

$$
\boxed{e_{180}=\pi-p_k}.
$$

| Situación | Consigna angular |
|---|---|
| Quedan más de $20^\circ$ | $\omega=\sigma\,0.30\,\mathrm{rad/s}$ |
| Quedan entre $1^\circ$ y $20^\circ$ | $\omega=\sigma\,0.10\,\mathrm{rad/s}$ |
| Falta $1^\circ$ o menos | Se ordena $\omega=0$ y se pasa a `PARADA_POST_180`. |

Tras esperar $0.8\,\mathrm s$, el nodo exige reposo lineal y angular. También comprueba que el rumbo final difiera como máximo $5^\circ$ de $\psi_0+\pi$ y que el desplazamiento del centro del robot durante el giro no supere $0.045\,\mathrm m$.

### 5.4. Condiciones de seguridad del giro

| Comprobación | Límite | Interpretación |
|---|---|---|
| Distancia LiDAR mínima | $d_{\min}\ge0.30\,\mathrm m$ | No girar demasiado cerca de una superficie observada. |
| Reposo previo | $0.8\,\mathrm s$ | Permitir que se complete la parada ante la pared. |
| Barridos de confirmación | 5 nuevos | Exigir observaciones sucesivas antes de iniciar la rotación. |
| Velocidad lineal odométrica | $|v_{\mathrm{odom}}|\le0.005\,\mathrm{m/s}$ | Exigir traslación residual pequeña. |
| Velocidad angular odométrica | $|\omega_{\mathrm{odom}}|\le0.020\,\mathrm{rad/s}$ | Exigir rotación residual pequeña. |
| Traslación durante giro | $\le0.045\,\mathrm m$ | Supervisar que la maniobra sea aproximadamente in situ. |
| Duración máxima | $23\,\mathrm s$ | Detener ante una maniobra que no termina. |
| Progreso angular admisible | No superar $195^\circ$ ni retroceder más de $4^\circ$ | Detectar sentido incorrecto o exceso de giro. |

Estas son **guardas del código**; no equivalen a una certificación del volumen barrido por el robot.

## 6. Detección del cruce durante el regreso


![Perfil teórico de aproximación](imagenes/comparacion_ida_y_vuelta.png)
### 6.1. Reutilizamos el detector, pero en sentido contrario

Después del giro se conserva la nueva referencia $\psi_{\mathrm{retorno}}$ y se inicia `RETORNO_BUSCAR_CRUCE`. Los detectores `referencia_lateral` y `borde_proximo` vuelven a buscar transiciones de pared a abertura a izquierda y derecha. Como el robot viene desde el extremo del ramal, la geometría se observa desde la dirección opuesta; las posiciones de los bordes deben expresarse en el **nuevo marco odométrico proyectado**.

Para cada borde medido desde el LiDAR, el código calcula una coordenada longitudinal aproximada, compensando el offset del sensor:

$$
\boxed{B_I=\operatorname{proj}_R(P)+x_{\mathrm{offset}}+b_I},\qquad
\boxed{B_D=\operatorname{proj}_R(P)+x_{\mathrm{offset}}+b_D},
$$

con $\operatorname{proj}_R(P)=P\cdot\mathbf u_R$. Estas expresiones representan la transformación longitudinal en el rumbo de retorno; en código se aplican mediante `proyectar_borde_en_odom(...)`.

### 6.2. Compatibilidad, estabilidad y centro

Dos bordes de un mismo cruce deben estar cerca uno del otro en coordenadas longitudinales:

$$
\boxed{|B_I-B_D|\le0.08\,\mathrm m.}
$$

Se conservan **cinco observaciones recientes por lado** y se exige que la dispersión de cada conjunto sea como máximo $0.05\,\mathrm m$. El código requiere además una racha de cinco verificaciones estables sobre esas ventanas. Una vez confirmada la geometría, congela la meta:

$$
\boxed{s_{\mathrm{centro,R}}=\frac{\operatorname{mediana}(B_I)+\operatorname{mediana}(B_D)}{2}+\frac{M}{2}.}
$$

Se reutiliza el ancho $M$ previamente congelado, cuya banda admitida en esta etapa es $0.55\le M\le1.0\,\mathrm m$. El faltante calculado al confirmar el centro debe encontrarse entre **0.30 m y 1.75 m**; fuera de ese intervalo se rechaza la meta.

**Advertencia:** se está redetectando el cruce, no se está suponiendo que la posición del centro de la ida puede reutilizarse sin transformaciones. La odometría continúa siendo una estimación local susceptible de deriva.

## 7. Aproximación y parada en el centro de regreso

### 7.1. Distancia restante

Con la meta congelada:

$$
\boxed{s_{\mathrm{restante,R}}=s_{\mathrm{centro,R}}-P\cdot\mathbf u_R.}
$$

Esta cantidad mide **únicamente el avance pendiente a lo largo del rumbo de retorno**; una desviación lateral no se suma a la distancia longitudinal.

Durante `RETORNO_APROXIMAR`, si ambas paredes son compatibles se estima $e_y$ mediante sus distancias; si se pierden, se recurre temporalmente a la referencia lateral odométrica congelada. Ese tramo sin paredes está limitado a $0.60\,\mathrm m$.

El control angular aplicado en esta aproximación es:

$$
\boxed{\omega=\operatorname{sat}(2.0e_y-1.3e_{\psi,R},-0.20,+0.20)},
\qquad e_{\psi,R}=\operatorname{wrap}(\psi-\psi_{\mathrm{retorno}}).
$$

En el código existe una banda muerta: si $|e_y|<0.005\,\mathrm m$ y $|e_{\psi,R}|<0.5^\circ$, se ordena $\omega=0$.

### 7.2. Parada y alcance

La condición de llegada es:

$$
\boxed{s_{\mathrm{restante,R}}\le0.025\,\mathrm m.}
$$

Se ordena velocidad cero, se pasa a `RETORNO_PARADA_CENTRO` y se espera $0.8\,\mathrm s$. Después se exige reposo odométrico y se comprueba que la posición no haya cambiado en exceso:

$$
\boxed{|s_{\mathrm{restante,R}}|\le0.050\,\mathrm m.}
$$

**Alcance implementado:** al completar este paso, `retorno_al_cruce.py` y su versión optimizada terminan. **No eligen automáticamente otro ramal**, ni implementan aún una exploración mediante DFS.

## 8. Optimización de la aproximación mediante velocidad

### 8.1. Diferencia entre la versión inicial y la optimizada

En `retorno_al_cruce.py`, durante `RETORNO_APROXIMAR`, la consigna es conservadora: $0.020\,\mathrm{m/s}$ cuando falta más de $0.16\,\mathrm m$ y $0.012\,\mathrm{m/s}$ cerca del centro.

La versión `retorno_al_cruce_optimizado.py` añade la función `velocidad_aproximacion(...)`, que permite velocidad mayor **únicamente si existen dos paredes confiables y observaciones suficientes**. La política no modifica la condición final de parada ni las guardas del recorrido.

### 8.2. Perfil de velocidad de aproximación optimizada

| Condición | Consigna $v$ | Interpretación |
|---|---|---|
| $s_{\mathrm{restante,R}}\le0.16\,\mathrm m$ | $0.012\,\mathrm{m/s}$ | Tramo final muy próximo al centro. |
| Faltan paredes confiables (fuera del tramo final) | $0.020\,\mathrm{m/s}$ | Avance odométrico cauteloso. |
| $0.16<s_{\mathrm{restante,R}}\le0.35\,\mathrm m$, con paredes | $0.020\,\mathrm{m/s}$ | Aproximación lenta. |
| $0.35<s_{\mathrm{restante,R}}\le0.55\,\mathrm m$, con paredes | $0.040\,\mathrm{m/s}$ | Velocidad nominal. |
| $s_{\mathrm{restante,R}}>0.55\,\mathrm m$, con paredes y cinco confirmaciones aptas, perfil rápido solicitado | $0.060\,\mathrm{m/s}$ | Tramo largo y estable. |
| $s_{\mathrm{restante,R}}>0.55\,\mathrm m$, sin habilitación rápida | $0.040\,\mathrm{m/s}$ | Conserva la velocidad nominal. |


### 8.3. ¿Qué se mantiene sin cambios?

Aunque cambiemos la velocidad, se conservan el cálculo del centro, el error longitudinal proyectado, el control angular, el límite de $0.60\,\mathrm m$ sin paredes, la validación de obstáculos y la parada final. **La mejora buscada es recorrer más rápidamente los tramos confiables, no reducir los márgenes de seguridad.**

## 9. Verificaciones de seguridad

La implementación combina comprobaciones en varias etapas, no un único umbral universal:

| Etapa | Guarda relevante | Interpretación |
|---|---|---|
| Seguimiento hacia pared terminal | Tiempo máximo $175\,\mathrm s$ y avance máximo $4.20\,\mathrm m$ | Limitar el recorrido de seguimiento. |
| Seguimiento hacia pared terminal | Desviación lateral odométrica $\le0.15\,\mathrm m$ | No alejarse demasiado de la referencia. |
| Giro de 180° | LiDAR $\ge0.30\,\mathrm m$ y traslación $\le0.045\,\mathrm m$ | Supervisar espacio y permanencia en el sitio. |
| Regreso | Tiempo máximo $165\,\mathrm s$ y recorrido máximo $4.20\,\mathrm m$ | Evitar navegación indefinida. |
| Regreso | Desviación lateral $\le0.10\,\mathrm m$ y rumbo $\le8^\circ$ | Limitar pérdida de trayectoria. |
| Regreso | Frente finito no inferior a $0.45\,\mathrm m$ | Interrumpir ante pared u obstáculo frontal cercano. |
| Regreso | Distancia mínima LiDAR mayor que $0.20\,\mathrm m$ | Supervisión de proximidad general. |
| Meta de regreso | $0.30\le s_{\mathrm{restante,R}}\le1.75\,\mathrm m$ al confirmar | Rechazar geometrías incompatibles. |
| Aproximación sin paredes | Longitud máxima $0.60\,\mathrm m$ | No depender indefinidamente de odometría. |
| Parada del regreso | Reposo $0.8\,\mathrm s$ y error residual $\le0.05\,\mathrm m$ | Confirmar inmovilidad y posición. |

Además, el controlador comprueba la presencia y antigüedad de `/scan` y `/odom`, detecta posibles publicadores externos de `/cmd_vel` y detiene ante incoherencias. Los límites se refieren a lo programado y no son garantías físicas fuera del escenario ensayado.

## 10. Integración por estados y ensayos

### 10.1. Secuencia integrada

```text
ESPERA → BUSCAR_CRUCE → APROXIMAR → PARADA_CENTRO
                                          ↓
                                  COMPROBAR_GIRO
                                          ↓
                         GIRANDO / continuación frontal
                                          ↓
                               ENTRAR_RAMAL
                                          ↓
                                 RECUPERACION
                                          ↓
                                 SEGUIR_RAMAL
                                          ↓
                               PARADA_FINAL_CRUCE
                                          ↓
                              COMPROBAR_RETORNO_180
                                          ↓
                                   GIRANDO_180
                                          ↓
                                  PARADA_POST_180
                                          ↓
                               RETORNO_BUSCAR_CRUCE
                                          ↓
                                 RETORNO_APROXIMAR
                                          ↓
                               RETORNO_PARADA_CENTRO
                                          ↓
                                    FIN DEL ENSAYO
```

El diagrama presenta el flujo principal. Las pausas de comprobación, los caminos específicos de `frente` y cualquier transición a `FALLO` se mantienen en los controladores heredados. Según el script ejecutado, la secuencia se detiene antes (por ejemplo, 5.1 termina después del giro de 180°).

### 10.2. Pruebas por script

Los scripts disponen de `--diagnostico` (pasivo por defecto) y `--mover` (autoriza publicar movimiento). Los controladores de regreso permiten `--direccion {izquierda,derecha,frente}`, `--sentido-retorno {izquierda,derecha}` y `--velocidad-recta {0.04,0.06}`. Estos argumentos determinan **qué ensayo se realiza**; no equivalen a una elección autónoma de exploración.

El diagnóstico `tests/diagnostico_tiempo_velocidad.py` escucha `/odom` y `/cmd_vel` y no publica velocidades. La comparación de tiempo simulado y real se hace con marcas temporales de odometría, sin requerir `/clock` conectado: 

$$
\boxed{\mathrm{RTF}_{\mathrm{obs}}=\frac{\Delta t_{\mathrm{sim}}}{\Delta t_{\mathrm{real}}}},\qquad
\boxed{v_{xy,\mathrm{sim}}=\frac{\Delta d_{xy}}{\Delta t_{\mathrm{sim}}}},\qquad
\boxed{v_{xy,\mathrm{real}}=\frac{\Delta d_{xy}}{\Delta t_{\mathrm{real}}}}.
$$

Aquí RTF es la relación observada entre tiempos del registro, no una garantía del desempeño del simulador. La velocidad comandada puede diferir de la velocidad odométrica y ambas de la velocidad aparente por segundo real.

## 11. Problemas, decisiones y limitaciones

| Problema o riesgo | Decisión implementada | Alcance o advertencia |
|---|---|---|
| Un avance rápido puede deteriorar la precisión cerca de intersecciones | Habilitar $0.06$ solo con referencias bilaterales estables | La velocidad rápida no está disponible en todos los estados. |
| La pared terminal puede llegar antes de terminar una desaceleración | Mantener dos umbrales frontales y prioridad de parada | Depende de las mediciones frontales válidas. |
| El ángulo final de 180° cruza la discontinuidad de $\pm\pi$ | Acumular incrementos angulares con `wrap` | Requiere incrementos entre muestras físicamente interpretables. |
| El robot puede desplazarse durante el giro | Medir deriva odométrica y exigir reposo | No sustituye una verificación geométrica completa de colisión. |
| La geometría del cruce se observa desde el lado contrario | Volver a detectar bordes proyectados en el rumbo de retorno | La odometría conserva error acumulado. |
| La detección podría variar entre barridos | Ventanas de bordes, medianas y confirmaciones | Los umbrales son específicos del escenario y del detector. |
| Las paredes desaparecen al acercarse al centro | Alternar a control odométrico temporal con límite de recorrido | Sin paredes se pierde precisión lateral. |
| El retorno puede completarse sin un plan global | Finalizar en el centro y no elegir otro ramal | La navegación exploratoria sigue pendiente. |
| El CSV histórico puede terminar antes de una transición final | Separar registros observados y funcionamiento implementado | No inferir estados que no figuran en el archivo. |
| La simulación no necesariamente corre a tiempo real | Diagnóstico pasivo de tiempos y velocidades | Se requieren registros completos para comparar rendimiento. |

## 12. Resumen de ecuaciones y archivos

### 12.1. Ecuaciones principales

| Nº | Ecuación | Uso |
|---|---|---|
| (1) | $\mathbf u_R=(\cos\psi_R,\sin\psi_R)$ | Dirección de regreso. |
| (2) | $\Delta s_R=(P-P_0)\cdot\mathbf u_R$ | Avance odométrico de regreso. |
| (3) | $\Delta l_R=(P-P_0)\cdot\mathbf n_R$ | Desviación lateral odométrica. |
| (4) | $\delta\psi_k=\operatorname{wrap}(\psi_k-\psi_{k-1})$ | Incremento angular por observación. |
| (5) | $p_k=\sigma\sum_{j=1}^k\delta\psi_j$ | Progreso dirigido hacia 180°. |
| (6) | $e_{180}=\pi-p_k$ | Ángulo pendiente del giro. |
| (7) | $|B_I-B_D|\le0.08\,\mathrm m$ | Compatibilidad longitudinal de bordes. |
| (8) | $s_{\mathrm{centro,R}}=(\operatorname{mediana}(B_I)+\operatorname{mediana}(B_D))/2+M/2$ | Centro del cruce durante el regreso. |
| (9) | $s_{\mathrm{restante,R}}=s_{\mathrm{centro,R}}-P\cdot\mathbf u_R$ | Distancia pendiente hacia centro. |
| (10) | $\omega=\operatorname{sat}(2e_y-1.3e_{\psi,R},-0.20,0.20)$ | Corrección angular en retorno. |
| (11) | $d_{\mathrm{normal}}=M/2-x_{\mathrm{offset}}+0.060$ | Parada frontal normal. |
| (12) | $d_{\mathrm{emergencia}}=M/2-x_{\mathrm{offset}}+0.015$ | Parada frontal de emergencia. |
| (13) | $\mathrm{RTF}_{\mathrm{obs}}=\Delta t_{\mathrm{sim}}/\Delta t_{\mathrm{real}}$ | Comparación de tiempos. |

### 12.2. Correspondencia con el repositorio

Todos los archivos siguientes están dentro de `navegacion_autonoma/fases/fase_5_retorno_y_velocidad/`:

| Ruta | Responsabilidad |
|---|---|
| `codigo/ensayo_velocidad_cruce_cuatro_direcciones.py` | Ensayo de perfil rápido en seguimiento de ramal. |
| `codigo/giro_retorno_180_cruce.py` | Validaciones y giro de 180°. |
| `codigo/retorno_al_cruce.py` | Reconocimiento y regreso conservador al centro. |
| `codigo/retorno_al_cruce_optimizado.py` | Perfil adaptativo durante aproximaciones de ida y vuelta. |
| `tests/diagnostico_tiempo_velocidad.py` | Medición pasiva de velocidad y relación de tiempos. |

La ejecución de estos scripts depende también de módulos en `navegacion_autonoma/control/` y `control/soporte_integracion/`. No es suficiente ejecutar un archivo aislado sin disponer de esas rutas en `PYTHONPATH` o de un entorno de ejecución equivalente.

