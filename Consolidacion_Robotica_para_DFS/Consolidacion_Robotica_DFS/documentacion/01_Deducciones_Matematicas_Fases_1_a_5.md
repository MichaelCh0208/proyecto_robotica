# Cuaderno de deducciones matemáticas y modelos de control — Fases 1 a 5

> **Tipo:** documento matemático consolidado, apto para GitHub y Obsidian sin complementos.  
> **Sistema:** TurtleBot3 Burger, Gazebo Harmonic, ROS 2 Jazzy, LiDAR 360°, odometría y comandos `TwistStamped`.  
> **Criterio de fidelidad:** las fórmulas y sus hipótesis se indican expresamente. La procedencia de cada modelo se vincula al archivo y fase; las fórmulas propuestas para DFS aparecen separadas de las ya validadas.  
> **Fuentes:** documentos de fase 1 y reporte experimental de fases 1–2 del propio ZIP, módulos Python de las fases 2–5 y registros de ensayos de esta conversación.

## 0. Notación y marco de referencia

| Símbolo | Significado | Unidades |
|---|---|---|
| $M$ | ancho libre de un pasillo | m |
| $r_i,\alpha_i$ | distancia y ángulo del rayo LiDAR $i$ | m, rad |
| $d_L,d_R$ | distancias aproximadamente perpendiculares a las paredes izquierda y derecha | m |
| $e_y$ | error lateral con la convención adoptada en el controlador | m |
| $e_\theta$ | error de orientación respecto al eje del pasillo | rad |
| $x_s$ | desplazamiento longitudinal del origen LiDAR respecto al centro del robot | m |
| $v,\omega$ | velocidades lineal y angular ordenadas | m/s, rad/s |
| $s$ | abscisa longitudinal proyectada sobre el rumbo de referencia | m |
| $s_I,s_D$ | posiciones longitudinales de los dos bordes de apertura | m |
| $s_c$ | posición longitudinal estimada del centro del cruce | m |
| $\theta_{\mathrm{ref}}$ | orientación de referencia conservada mientras faltan paredes | rad |
| $R$ | aproximación al radio del robot usada para comprobar separaciones | m |

Por convención ROS: eje $x$ hacia delante del robot, $y$ hacia la izquierda y giro positivo antihorario. **No extrapolar automáticamente el signo de $e_y$ en fórmulas de distintos módulos**: verificar cada implementación. El centro nominal del cruce experimental en + está aproximadamente en $(2.60,0)$; es **dato del escenario de prueba**, no parámetro que deba conocer DFS.

---

## Fase 1 — Control y seguridad en un pasillo recto

### 1.1. Problema geométrico

Si las dos paredes paralelas delimitan un pasillo de ancho $M$, el eje longitudinal está a $M/2$ de cada pared. Para el escenario nominal:

$$
M=0.80\ \mathrm m,\qquad d_{\mathrm{centro,obj}}=M/2=0.40\ \mathrm m.
$$

El modelo supone que el robot se encuentra entre paredes aproximadamente paralelas. El objetivo es centrarlo sin perder distancia de seguridad lateral y detenerse antes de la pared final.

### 1.2. Conversiones de LiDAR

El LiDAR no genera necesariamente muestras en grados exactos; la dirección del índice $i$ es:

$$
\alpha_i=\alpha_{\min}+i\Delta\alpha,
\qquad i\approx\operatorname{round}\left(\frac{\alpha_{\mathrm{pedida}}-\alpha_{\min}}{\Delta\alpha}\right).
$$

Para una lectura válida en coordenadas polares:

$$
P_i=(x_i,y_i)=(r_i\cos\alpha_i,\ r_i\sin\alpha_i).
$$

La validación incluye intervalos `range_min`–`range_max`, muestras no finitas y dispersión de la señal. No se interpreta automáticamente un `inf` frontal como un obstáculo.

### 1.3. Error lateral deducido con dos paredes

Denotemos $e_y$ positivo hacia la izquierda. Bajo paredes paralelas y medición perpendicular:

$$
d_L=\frac M2+e_y,\qquad d_R=\frac M2-e_y.
$$

Por suma y resta:

$$
\boxed{\widehat M=d_L+d_R},\qquad
\boxed{e_y=\frac{d_L-d_R}{2}}.
$$

Si los rayos se inclinan ligeramente respecto a la normal y las distancias crudas son $r_L,r_R$:

$$
\boxed{e_y\approx\frac{r_L-r_R}{2}\cos e_\theta}.
$$

La última ecuación requiere que las paredes sean paralelas y que los rayos representen la misma sección transversal. En el código se usan estimaciones de distancia perpendicular y, según disponibilidad, el error de una sola pared y un ancho previamente conservado. **No debe actualizarse $M$ con lecturas contaminadas por una apertura.**

### 1.4. Estimación angular de una pared

Dados los puntos LiDAR $(x_i,y_i)$ de un sector lateral, se aproxima una recta:

$$y=mx+b.$$

El ajuste de mínimos cuadrados puede expresarse como:

$$
\bar x=\frac1n\sum_i x_i,\quad\bar y=\frac1n\sum_i y_i,
\quad m=\frac{\sum_i(x_i-\bar x)(y_i-\bar y)}{\sum_i(x_i-\bar x)^2},
\quad b=\bar y-m\bar x.
$$

Un esquema robusto efectúa un segundo ajuste con puntos próximos a la recta. La orientación inferida del pasillo es:

$$\boxed{e_{\theta,L}=-\arctan(m)}.$$

La selección del sector y el signo de la inclinación dependen del marco del robot. La procedencia concreta del cálculo bilateral y del filtrado está en `soporte_integracion/recuperacion_pasillo_l_v2.py`.

### 1.5. Envolvente de seguridad

Se aproxima la huella del robot mediante un radio efectivo $R$ y una reserva $\varepsilon$:

$$
\frac M2\ge R+\varepsilon,\qquad
\boxed{h=\frac M2-|e_y|-(R+\varepsilon)}.
$$

En el informe original se discutieron $R=0.15$ m y una reserva local de $0.05$ m. La condición anterior es geométrica y no sustituye el análisis de barridos, ruedas, incertidumbre o margen dinámico.

### 1.6. Control de orientación y centrado

Un control conceptual de rumbo objetivo tiene forma:

$$
\theta_{\mathrm{obj}}=\operatorname{sat}\!\left(\frac{K_y}{K_\theta}e_y,\ -\theta_{\max},\theta_{\max}\right),
$$

$$
\boxed{\omega=\operatorname{sat}\!\left(K_\theta(\theta_{\mathrm{obj}}-e_{\theta,L}),\ -\omega_{\max},\omega_{\max}\right)}.
$$

La versión estudiada en fase 1 utilizó $K_y=2.0$ y $K_\theta=1.0$, con saturación del rumbo deseado alrededor de $\pm10^\circ$ y, en aquel ensayo, $|\omega|\le0.30$ rad/s. **No confundir estos límites históricos con los de fases posteriores** (que pueden imponer, por ejemplo, 0.20 rad/s).

La idea central deducida fue **corregir primero la orientación deseada y ajustar el giro mientras se avanza**, evitando apuntar demasiado tiempo hacia la pared opuesta y sobrepasar el centro. En el centro, $e_y\approx0$, el rumbo objetivo decae a cero.

### 1.7. Coherencia LiDAR–odometría

La odometría proporciona una segunda fuente temporal de referencia:

$$
\theta_{\mathrm{ref}}=\operatorname{wrap}(\theta_{O,0}-e_{\theta,L,0}),
$$
$$
e_{\theta,O}=\operatorname{wrap}(\theta_O-\theta_{\mathrm{ref}}),\qquad
\Delta_\theta=\left|\operatorname{wrap}(e_{\theta,L}-e_{\theta,O})\right|.
$$

Se analizaron tolerancias de coherencia próximas a $5^\circ$ y confirmaciones por barridos. Las reglas precisas se deben consultar por módulo porque evolucionaron a lo largo de las fases.

### 1.8. Desplazamiento físico del LiDAR y regla frontal

El origen del LiDAR no coincide necesariamente con el centro geométrico del robot. El análisis de fase 1 estimó un desplazamiento longitudinal:

$$\boxed{x_s\approx-0.035\ \mathrm m}.$$

Para una pared frontal perpendicular al rumbo:

$$d_{\mathrm{centro}}\approx d_{\mathrm{LiDAR}}+x_s.$$

La detención experimental con ancho $M$ y reserva frontal $\delta_f$ se traduce al umbral LiDAR:

$$
\boxed{d_{\mathrm{LiDAR,umbral}}=M/2+\delta_f-x_s}.
$$

Con $M=.80$, $\delta_f=.060$ y $x_s=-.035$:

$$d_{\mathrm{LiDAR,umbral}}=.400+.060+.035=\boxed{.495\ \mathrm m}.$$

En fases posteriores se conserva también un umbral de emergencia (margen menor) y filtrado temporal; la lectura frontal no se decide por un único rayo arbitrario.

### 1.9. Frenado y distancia de reserva

Como aproximación explicativa (no ley exacta del simulador):

$$d_{\mathrm{parada}}\lesssim v t_r+\frac{vt_f}{2}+\delta,$$

donde $t_r$ es latencia de reacción y $t_f$ es tiempo de deceleración. La fase 1 realizó ensayos de frenado y mantuvo margen por incertidumbre, aunque la parada observada fue muy rápida. Para DFS será crucial mantener ese criterio y no reducir reservas solo por aumentar velocidad.

**Fuente primaria:** `Informe_Fase_1_Definitivo/Fase_1_Analisis_y_Deducciones.md` (13 secciones) y `Reporte_Experimental_Navegacion_Autonoma_Fases_1_y_2.md`.

---

## Fase 2 — Detección y navegación de esquina en L

### 2.1. Por qué el seguimiento bilateral deja de servir

En el punto donde una pared termina, deja de existir un par de distancias perpendiculares comparables. El error lateral bilateral pierde sentido, aunque el robot siga estando en un corredor navegable. Se decidió separar la aproximación, la comprobación del giro, la rotación y la recuperación posterior.

### 2.2. Identificación angular de una apertura

Para una pared lateral situada a distancia $d$, el rayo con ángulo $\alpha$ debería recorrer aproximadamente:

$$\boxed{r_{\mathrm{pared}}(\alpha)\approx\frac{d}{|\sin\alpha|}}.$$

Si una región contigua de rayos supera significativamente esa distancia o alcanza el rango del sensor y es seguida por una región compatible con pared, se identifica un borde candidato. La posición longitudinal del borde, respecto al LiDAR, es:

$$\boxed{\Delta x\approx\frac d{|\tan\alpha_b|}}.$$

Se evitó clasificar una apertura por una muestra aislada; se exigieron grupos de anomalías, transición de borde y persistencia. El estudio experimental de fase 2 comparó posiciones $x\approx1.50,1.90,2.10$ m, con un reconocimiento progresivo del borde.

### 2.3. Determinar el punto geométrico de giro

En la L original, las paredes longitudinales relevantes se encuentran en $x_{\mathrm{interior}}\approx2.20$ y $x_{\mathrm{frente}}\approx3.00$; por tanto el eje del nuevo ramal queda en:

$$\boxed{x_c=\frac{2.20+3.00}{2}=2.60\ \mathrm m}.$$

El controlador no debe usar necesariamente esos números al navegar: puede reconstruir el centro mediante distancias y ancho medido. En la fase de L, se dedujo además la regla de parada antes del giro usando la pared frontal y $M/2$ más la reserva.

### 2.4. Giro in situ de $\pm90^\circ$

Para un robot diferencial sin traslación durante la maniobra:

$$\dot x=v\cos\theta,\qquad\dot y=v\sin\theta,\qquad\dot\theta=\omega,\qquad v=0.$$

El objetivo angular es:

$$\boxed{\theta^*=\operatorname{wrap}(\theta_0\pm\pi/2)}.$$

Se emplearon velocidades angulares por etapas: aproximadamente 0.30 rad/s lejos del objetivo y 0.10 rad/s en los últimos grados, con freno al alcanzar la tolerancia. También se comprobaron márgenes del contorno respecto a paredes y el desplazamiento no deseado.

### 2.5. Reaparición de pared y recuperación

Inmediatamente después del giro, puede no haber una pared lateral suficientemente larga para un ajuste robusto. De ahí el avance provisional con odometría y vigilancia LiDAR, seguido de control por pared derecha o por ambas paredes cuando reaparecen.

Para el error lateral con ambas paredes:

$$e_y=\frac{d_L-d_R}{2}.$$

Si solo es fiable la derecha y existe ancho congelado:

$$e_y\approx\frac{\widehat M}{2}-d_R,$$

con una convención de signo que debe comprobarse contra el módulo de recuperación. No se admite un tramo indefinido a ciegas. La recuperación exige ventanas de barridos estables, tolerancias angulares y laterales, y avance posterior mínimo al instante de detección.

### 2.6. Lo que se dedujo sobre la trayectoria

No basta con «corregir primero el error lateral». La corrección lateral exige orientar el vector velocidad, por lo que el robot debe empezar a enderezarse *antes* de llegar al centro. En términos cinemáticos para error angular pequeño:

$$\dot e_y\approx v\sin e_\theta.$$

Esta relación explica que una orientación más grande genere convergencia lateral más rápida pero también mayor riesgo de sobrepaso. El control implementado reduce el rumbo deseado al disminuir $|e_y|$.

**Fuente:** documentos de fase 2 y archivos `navegacion_l_integrada.py`, `geometria_l.py`, `soporte_integracion/detector_aperturas_v2.py` y `soporte_integracion/recuperacion_pasillo_l_v2.py`.

---

## Fase 3 — Intersección en T

### 3.1. Generalización de la L

La intersección en T ofrece dos salidas laterales donde antes había una sola. La primera dificultad es confirmar que ambas aperturas corresponden a la misma intersección y no a anomalías de LiDAR de momentos distintos.

Se mantuvo el esquema: detectar, aproximar, comprobar la posición de giro, girar $\pm90^\circ$, entrar al ramal, recuperar paredes y seguir hasta una pared terminal. El robot se detiene antes del extremo terminal; no atraviesa muros.

### 3.2. Compatibilidad longitudinal de bordes

Para una pareja de posiciones longitudinales estimadas $s_I,s_D$:

$$\boxed{|s_I-s_D|\le\tau_b}$$

debe verificarse antes de promediar. Cuando las diferencias son pequeñas respecto a la incertidumbre del detector, la mejor estimación simétrica sencilla es:

$$\boxed{\widehat s_b=\frac{s_I+s_D}{2}}.$$

La regla evita sesgo sistemático por elegir siempre el borde izquierdo o derecho. Sin estimaciones de varianza independientes no es justificable introducir pesos distintos. En el mundo T, el centro geométrico del nuevo corredor se encuentra aproximadamente a medio ancho más allá del comienzo de las aperturas.

### 3.3. Posición de parada y orientación

Se utiliza odometría para proyectar la distancia restante a la posición deseada y reducir $v$. Una vez detenido, se gira in situ, con $v=0$ y $\omega$ de signo correspondiente a izquierda/derecha. La fase T confirmó la utilidad de reutilizar el control de giro de L y el filtro de recuperación bilateral.

### 3.4. Incertidumbre y calidad de paredes

La regresión lineal sobre puntos LiDAR puede fallar si:

- hay muy pocos puntos;
- la extensión longitudinal observada es insuficiente;
- la varianza de las abscisas es insuficiente para ajustar una recta;
- la distancia resultante cae fuera del intervalo esperado;
- la orientación ajustada excede la tolerancia.

El caso derecho tuvo una parada segura al perder confianza en la pared; una repetición confirmó recuperación. Esto motivó añadir diagnóstico del rechazo en lugar de ensanchar arbitrariamente los límites de seguridad.

### 3.5. Conclusión matemática

L y T no requieren «matemáticas de control diferentes», sino **detectar qué hipótesis geométricas están vigentes**. La política cambia según se disponga de dos paredes, una pared, o temporalmente ninguna pared confiable, y cada caso necesita su propio límite de desplazamiento.

**Fuente:** `diagnostico_interseccion_t.py`, `aproximacion_interseccion_t.py`, `giro_interseccion_t.py`, `recuperacion_interseccion_t.py`, `seguimiento_final_interseccion_t.py`.

---

## Fase 4 — Cruce de cuatro direcciones

### 4.1. Por qué no basta un rayo diagonal

Cuando aparecen dos aperturas, los extremos visibles de las paredes **no constituyen necesariamente una sola diagonal de una pared**. La longitud de cada rayo, su ángulo y el marco del sensor deben proyectarse individualmente. Un promedio de rayos sin transformación geométrica mezcla magnitudes distintas.

Por ello se conservó la **última estimación confiable del ancho**, se encontraron dos bordes longitudinales compatibles y se estimó la posición del centro con odometría proyectada.

### 4.2. Estimar el ancho de manera local

Para distancias laterales aproximadamente perpendiculares:

$$\boxed{\widehat M_k=d_{L,k}+d_{R,k}}.$$

La estimación es admisible solo cuando ambos lados muestran pared y la geometría supera filtros de estabilidad. Se dispone de una secuencia $\widehat M_k$; una mediana de observaciones aceptadas disminuye sensibilidad a puntos atípicos:

$$\boxed{\widehat M=\operatorname{mediana}(\widehat M_1,\ldots,\widehat M_n)}.$$

Cuando comienza la apertura, se congela el último ancho confiable. Esto respeta la hipótesis del simulador de ancho nominal constante, pero no depende de introducir $0.80$ como verdad incuestionable.

### 4.3. De borde LiDAR a posición odométrica

El LiDAR estima la distancia longitudinal $\Delta x$ del borde respecto al sensor. Para trasladar esa medida al marco de odometría se incorpora el desplazamiento $x_s$ y la rotación global del robot.

Sea $p_O=(x_O,y_O)$, yaw actual $\theta$, y rumbo de referencia $\theta_r$. La posición del borde en el mundo odométrico es:

$$
p_b=p_O+R(\theta)\begin{bmatrix}x_s+\Delta x\\\Delta y\end{bmatrix},
\quad R(\theta)=\begin{bmatrix}\cos\theta&-\sin\theta\\\sin\theta&\cos\theta\end{bmatrix}.
$$

La abscisa sobre el rumbo de interés:

$$\boxed{s_b=p_b\cdot(\cos\theta_r,\sin\theta_r)}.$$

En `soporte_integracion/geometria_cruce.py` existe precisamente `proyectar_borde_en_odom` para esta transformación.

### 4.4. Compatibilidad y centro de la intersección

Después de verificar que ambos bordes son compatibles:

$$|s_I-s_D|\le\tau_b,\qquad \tau_b=0.08\ \mathrm m\quad\text{(valor en fase 4.2)}.$$

Se define:

$$\widehat s_b=\frac{s_I+s_D}{2}.$$

Si el borde coincide con el comienzo longitudinal de la nueva sección transversal y el pasillo tiene ancho $M$, su centro queda a medio ancho:

$$\boxed{\widehat s_c=\frac{s_I+s_D}{2}+\frac{\widehat M}{2}}.$$

**La suma de $M/2$ depende de la geometría del escenario**: en una intersección irregular o con paredes retranqueadas, podría no representar su centro real. Esta fórmula se validó en el mundo de anchos fijos y cruces ortogonales.

### 4.5. Aceptar el centro sin utilizar paredes frontales lejanas

La estimación longitudinal de bordes no requiere paredes frontales distantes (algunas pueden estar fuera del alcance del LiDAR). Se requiere evidencia repetida de ambos bordes, coincidencia longitudinal y continuidad adecuada del pasillo. `soporte_integracion/geometria_cruce.py` utiliza los sectores laterales y un criterio de transición de apertura a pared, no los cierres extremos para centrar.

### 4.6. Distancia restante proyectada

Si $s$ es la proyección de la posición actual del robot sobre el rumbo de aproximación:

$$\boxed{d_{\mathrm{restante}}=\widehat s_c-s}.$$

La integración de velocidad da una interpretación temporal sencilla para velocidad aproximadamente constante:

$$t_{\mathrm{aprox}}\approx\frac{d_{\mathrm{restante}}}{v}.$$

**Esta es una estimación, no una orden de movimiento a tiempo fijo**, porque $v$ cambia por seguridad y la odometría proporciona una medida mejor de la distancia realmente recorrida.

### 4.7. Política de aproximación y giro

Al estar cerca de la región abierta, la pérdida de ambas paredes es previsible. Se mantiene una referencia de rumbo de odometría y se impone un límite de distancia sin paredes. Después de la parada cerca del centro se ejecuta el giro $\pm\pi/2$, o una continuación frontal ($0$), y se recuperan paredes al entrar en el ramal.

### 4.8. Parada terminal

Se reutiliza la regla frontal de fase 1, ahora con el ancho medido localmente:

$$\boxed{d_{\mathrm{parada}}=\widehat M/2+\delta_n-x_s}.$$

En `seguimiento_final_cruce_cuatro_direcciones.py`: `MARGEN_NORMAL=0.060`, `MARGEN_EMERGENCIA=0.015`, `HISTORIAL=5`. Con $\widehat M\approx0.80$, se obtienen aproximadamente $d_{\mathrm{parada}}=0.495$ m y $d_{\mathrm{emergencia}}=0.450$ m según el mismo marco geométrico.

**Fuente:** `soporte_integracion/geometria_cruce.py`, `diagnostico_cruce_cuatro_direcciones.py`, `aproximacion_cruce_cuatro_direcciones.py`, `giro_cruce_cuatro_direcciones.py`, `recuperacion_cruce_cuatro_direcciones.py` y `seguimiento_final_cruce_cuatro_direcciones.py`.

---

## Fase 5 — Giro de 180°, regreso y optimización

### 5.1. Por qué retroceder no es conducir en reversa

La maniobra validada es **girar 180° y avanzar hacia la intersección en un nuevo rumbo**, no ordenar $v<0$. Esta elección permite que el LiDAR frontal siga supervisando el sentido real de marcha y que las leyes de seguimiento se reutilicen.

### 5.2. Giro acumulado de 180°

Un objetivo absoluto se escribe:

$$\theta^*=\operatorname{wrap}(\theta_0\pm\pi).$$

Pero si se mide la rotación progresiva por diferencias de ángulos, hay que corregir el salto $+\pi\leftrightarrow-\pi$:

$$\Delta\theta_k=\operatorname{wrap}(\theta_k-\theta_{k-1}),\qquad
\boxed{\Theta_{\mathrm{acum}}=\sum_k\Delta\theta_k}.$$

La parada se hace cuando la rotación acumulada se acerca a $\pm\pi$, conservando $v=0$. El script de fase 5.1 controla además la distancia LiDAR mínima, el movimiento involuntario y la duración máxima del giro. En el archivo existente: `MIN_DIST_GIRO=0.30`, `MAX_DESPLAZAMIENTO=0.045`, `TOL_FINAL=5°`.

### 5.3. Regresar por una orientación opuesta

El rumbo nuevo es aproximadamente:

$$\theta_{\mathrm{vuelta}}=\operatorname{wrap}(\theta_{\mathrm{ida}}+\pi).$$

Proyectando sobre ese rumbo:

$$s_{\mathrm{vuelta}}(p)=p\cdot(\cos\theta_{\mathrm{vuelta}},\sin\theta_{\mathrm{vuelta}}).$$

El avance desde el inicio del retorno es:

$$\Delta s=s_{\mathrm{vuelta}}(p)-s_{\mathrm{vuelta}}(p_0).$$

El robot detecta nuevamente bordes y reconstruye el centro **desde la orientación de regreso**. No necesita recordar una distancia nominal fija al cruce, lo cual es relevante para un laberinto desconocido.

### 5.4. Seguridad del retorno

En `retorno_al_cruce_optimizado.py` se observan: máximo de retorno $4.20$ m, tiempo máximo $165$ s, desviación lateral máxima $0.10$ m, angular de $8°$, cinco confirmaciones y tolerancia de parada al centro $0.025$ m. Estos valores son límites de ese módulo, **no una especificación completa del futuro sistema DFS**.

### 5.5. Perfil de velocidad adaptativo final

La velocidad máxima experimentada para los pasillos confiables es $0.060$ m/s. En fase 5.3, la función `velocidad_aproximacion` aplica:

$$
v(d)=\begin{cases}
0.012,&d\le0.16,\\
0.020,&d>0.16\text{ y no hay dos paredes confiables},\\
0.020,&0.16<d\le0.35,\\
0.040,&0.35<d\le0.55,\\
0.060,&d>0.55\text{ y hay confirmaciones suficientes},\\
0.040,&\text{en otro caso con paredes fiables}.
\end{cases}
$$

Además, el perfil rápido depende del estado de percepción y de errores laterales/angular limitados. **La política no equivale a usar siempre 0.060 m/s**: al entrar al nuevo ramal sin paredes confiables se conserva el avance lento (por ejemplo, 0.013 m/s) hasta la recuperación.

### 5.6. Coherencia de tiempo y velocidad

La comparación entre reloj real y tiempo ROS de odometría permite calcular:

$$RTF=\frac{\Delta t_{\mathrm{sim}}}{\Delta t_{\mathrm{real}}},\qquad
v_{xy,\mathrm{sim}}=\frac{\sqrt{\Delta x^2+\Delta y^2}}{\Delta t_{\mathrm{sim}}}.$$

Cuando $RTF\approx0.98$ y $v_{\mathrm{cmd}}\approx v_{\mathrm{odom}}\approx0.060$ m/s, la simulación ejecuta la consigna. Se detectó previamente una doble publicación de parada/movimiento durante retorno, que disminuía la velocidad efectiva; al corregir la publicación, la frecuencia de consignas volvió a aproximadamente 20 Hz en tramos de desplazamiento.

### 5.7. Precisión de la parada en un punto nominal

Para una pose final de Gazebo $p_f=(x_f,y_f)$ y centro nominal $p_c=(x_c,y_c)$:

$$\boxed{e_p=\sqrt{(x_f-x_c)^2+(y_f-y_c)^2}}.$$

Para orientación deseada $\theta_c$:

$$\boxed{e_\theta=\operatorname{wrap}(\theta_f-\theta_c)}.$$

Ejemplo frontal optimizado de 2026-12-01: $p_f=(2.621650,-0.000606)$, $p_c=(2.600,0)$, yaw final $3.140610$ rad y rumbo esperado $\pi$:

$$e_p\approx0.021658\ \mathrm m=2.17\ \mathrm{cm},\qquad |e_\theta|\approx0.0563^\circ.$$

Una pose de Gazebo es medida de simulación y el faltante de odometría es **otra magnitud**. No identificarlos entre sí ni atribuir una diferencia de centímetros a un solo factor sin ensayos repetidos.

### 5.8. Separación entre comprobación experimental y modelo

Las tres direcciones completaron el ciclo ida-vuelta y se observó precisión final de algunos centímetros en el mundo +. Eso **no prueba todavía**: funcionamiento sin límite de longitud en un laberinto arbitrario, asociación de nodos, integración DFS, robustez ante lecturas defectuosas o manejo de múltiples ciclos conectados.

---

## Síntesis transversal: las seis invariantes que deben sobrevivir a DFS

1. **Percepción confiable:** no usar una lectura aislada como certeza geométrica.
2. **Ancho local congelado:** al detectar un borde, conservar el último $\widehat M$ aceptado.
3. **Posición de centro por bordes compatibles:** primero prueba de coherencia; después promedio y desplazamiento $\widehat M/2$.
4. **Velocidad según confianza y distancia restante:** limitar $v$ antes de abrirse el cruce, al entrar a un ramal o cerca de la pared terminal.
5. **Giros con traslación nula y límites explícitos:** comprobar espacio, duración, desplazamiento involuntario y tolerancia angular.
6. **Una única fuente de consigna motriz:** ningún módulo DFS debe duplicar publicación de parada y avance.

## Preguntas matemáticas pendientes para la futura fase 6 (NO resueltas)

- ¿Qué tolerancia de posición y orientación permite reconocer de forma estable el mismo cruce tras recorrer varios tramos con deriva odométrica?
- ¿Cómo registrar incertidumbre de la pose de cada nodo sin afirmar exactitud métrica absoluta?
- ¿Cómo distinguir un lazo real del laberinto de una nueva intersección visualmente semejante?
- ¿Qué hacer ante anchos variables o cruces no ortogonales? La ecuación de $M/2$ debe revisarse para esas geometrías.
- ¿Cómo demostrar que la supervisión de seguridad domina cualquier orden del planificador DFS?

## Tabla de trazabilidad: ecuación → fase → función

| Modelo | Fases | Implementación / fuente |
|---|---|---|
| $e_y=(d_L-d_R)/2$ | 1, 2, 3, 4, 5 | Informe F1; ajustes y compatibilidad en `recuperacion_pasillo_l_v2.py` |
| Recta lateral y $e_\theta=-\arctan m$ | 1–5 | F1; `recuperacion_pasillo_l_v2.py` |
| $d_{\mathrm{umbral}}=M/2+\delta-x_s$ | 1, 2, 3, 4, 5 | Informe F1; `seguimiento_final_cruce_cuatro_direcciones.py` |
| $r_{\mathrm{esperado}}=d/|\sin\alpha|$ | 2, 3, 4, 5 | `detector_aperturas_v2.py`; `geometria_cruce.py` |
| $\Delta x=d/|\tan\alpha_b|$ | 2, 3, 4, 5 | `geometria_cruce.borde_proximo` |
| $s_b=\operatorname{proy}_{\theta_r}(p_b)$ | 4, 5 | `geometria_cruce.proyectar_borde_en_odom` |
| $s_c=(s_I+s_D)/2+M/2$ | 3, 4, 5 | Análisis T/+; `aproximacion_cruce_cuatro_direcciones.py` y retorno |
| $\Delta\theta=\operatorname{wrap}(\theta_k-\theta_{k-1})$ | 5 | `giro_retorno_180_cruce.py` |
| $v(d)$ por tramo y confianza | 5.3 | `retorno_al_cruce_optimizado.velocidad_aproximacion` |
| $RTF=\Delta t_{sim}/\Delta t_{real}$ | 5.3.1 | `diagnostico_tiempo_velocidad.py` |

**Nota final:** para conservar todo el desarrollo original de la fase 1, consultar el informe definitivo de 49.802 bytes y sus figuras; este cuaderno no sustituye sus deducciones, gráficos ni tablas extensas de validación.
