# Informe consolidado de experimentos, evolución del controlador, errores y soluciones

> **Fases cubiertas:** 1. Pasillo recto; 2. Esquina L; 3. Intersección T; 4. Cruce +; 5. Retorno autónomo y optimización.  
> **Origen de evidencia:** proyecto ZIP entregado en esta conversación, documentación original, CSV disponibles y logs/capturas proporcionados durante las pruebas.  
> **Convención:** «verificado por CSV» se reserva para valores leídos en los CSV del ZIP; «observado en log/captura» para pruebas suministradas en conversación. Un valor no encontrado no se inventa.  
> **Estado:** informe de consolidación; **no indica que DFS ya funcione**.

## 1. Metodología experimental y criterios de calidad

Se trabajó de manera incremental: (i) formular hipótesis geométricas, (ii) diseñar diagnóstico pasivo sin `/cmd_vel`, (iii) habilitar movimiento solo cuando las referencias eran coherentes, (iv) registrar datos en CSV, (v) inspeccionar la pose real de `burger` en Gazebo, (vi) corregir el problema sin debilitar umbrales, y (vii) repetir para izquierda, derecha y frente.

### Métricas utilizadas

| Métrica | Definición | Interpretación / limitación |
|---|---|---|
| $\widehat M$ | ancho estimado con dos paredes | Depende de la confiabilidad de ambas superficies |
| $e_y$ | error lateral LiDAR | Local, distinto del error global Gazebo |
| $e_\theta$ | desviación angular de pared o odometría | Hay que especificar referencia |
| $d_f$ | distancia frontal | Sensor LiDAR, no centro del robot |
| $s_I-s_D$ | desacuerdo longitudinal entre dos bordes | Verifica pertenencia a mismo cruce |
| $d_{\mathrm{restante}}$ | meta odométrica menos proyección actual | No es error global de pose |
| $e_p$ | distancia euclidiana Gazebo al centro nominal | Métrica independiente para la escena conocida |
| $v_{cmd},v_{odom}$ | velocidad ordenada y medida | Prueba de ejecución de perfil |
| RTF | $\Delta t_{sim}/\Delta t_{real}$ | Distingue lentitud de simulación de fallo de control |
| tasa `/cmd_vel` | mensajes recibidos por segundo | Detecta duplicaciones de publicación |

Para el recorrido completo se recopilaron ensayos individuales, **no muestras independientes suficientes para estimar tasas de fallo o intervalos de confianza**. Cualquier afirmación de robustez más allá de las condiciones ensayadas permanece pendiente.

---

## 2. Fase 1 — Pasillo recto y seguridad

### 2.1. Preguntas iniciales

- ¿Cómo calcular centrado y orientación sin depender de la pose real de Gazebo como entrada al controlador?
- ¿Cómo filtrar el ruido de distancia LiDAR?
- ¿Cómo convertir la distancia frontal del sensor a distancia física respecto al centro del robot?
- ¿Cómo asegurar que el robot se detenga antes de la pared y no colisione lateralmente al corregirse?

### 2.2. Deducciones aplicadas

Se construyó el error lateral $e_y=(d_L-d_R)/2$ y se ajustó una recta de pared para obtener $e_\theta=-\arctan(m)$. La ley de control definió un rumbo objetivo limitado y una consigna angular también saturada. Para la pared terminal se introdujo el offset físico del LiDAR ($x_s\approx-0.035$ m) y una reserva adicional:

$$d_{umbral}=M/2+0.060-x_s\approx0.495\ \mathrm m.$$

### 2.3. Errores y correcciones

| Hallazgo | Efecto | Corrección / decisión | Estado de verificación |
|---|---|---|---|
| Los rayos laterales no caían exactamente en 60° o 120° | Sesgo en cálculos de geometría | Usar ángulo real por `angle_min + i*angle_increment` | Documentado en informe F1 |
| Ruido y variación de lecturas detenido | Falsas correcciones/alarma | Filtrar, usar mediana y confirmar barridos | Ensayos F1 |
| Cálculo lateral sin corrección de giro grande | Error geométrico | Estimar también orientación de pared, limitar rango de operación | Ensayos F1 |
| El origen LiDAR no coincidía con centro del robot | Umbral frontal incorrecto | Compensar con $x_s\approx-0.035$ m | Deducción y prueba F1 |
| Riesgo de corregir posición demasiado tarde | Sobrepaso del eje | Rumbo objetivo progresivo que decae antes de llegar al centro | Validación de pruebas combinadas F1 |
| Distancia final no igual al umbral exacto | Confusión entre última muestra, odometría y frenado | Analizar por separado posición Gazebo, señal LiDAR y temporización | Documentado F1 |

### 2.4. Resultados conservados

El informe experimental original incluye un ensayo de reacción con tiempos de aproximadamente 0.0291 s y 0.0353 s, y distancias residuales de orden inferior a 1 mm en esa simulación. Estas mediciones son **caracterización de dos ensayos**, no un tiempo de frenado garantizado para cualquier escenario.

**Archivos de referencia:** `Informe_Fase_1_Definitivo/Fase_1_Analisis_y_Deducciones.md`; `Reporte_Experimental_Navegacion_Autonoma_Fases_1_y_2.md`.

---

## 3. Fase 2 — Navegación en L

### 3.1. Plan experimental

Se dividió una maniobra compleja en detección de apertura, aproximación longitudinal, comprobación de margen de giro, rotación de 90°, recuperación dentro del nuevo corredor y seguimiento final. Los CSV correspondientes permanecen en `resultados_fase2/`.

### 3.2. Resultados y evolución

| Etapa | Evidencia destacada | Conclusión limitada |
|---|---|---|
| Detección de apertura | Los ensayos documentados en $x\approx1.50,1.90,2.10$ muestran que a 1.50 m no se completaba aún la racha requerida y más cerca sí | Confirmación temporal evita disparos prematuros |
| Aproximación | En una prueba la pose fue $(2.543400,0.001824,-0.006692)$ | El centro de maniobra calculado resultó coherente en ese ensayo |
| Giro 90° aislado | Resumen en informe experimental: diez giros dentro de 1° por odometría | Giro controlado dentro de ese protocolo |
| Recuperación | Corrigió errores laterales al avanzar de forma limitada y recuperar pared(es) | No es necesario fijar el rumbo exacto solo con el giro |
| Seguimiento final | El controlador integrado completa la L y detiene en pared | Validación funcional del escenario L |

La geometría nominal utilizada incluyó $x=2.20$ m (borde interior) y $x=3.00$ m (pared frontal) para obtener centro transversal de 2.60 m. **No integrar estas coordenadas fijas en DFS**.

### 3.3. Errores y soluciones

| Problema | Diagnóstico | Solución aplicada o decisión |
|---|---|---|
| Desaparición de pared izquierda tras girar | Error bilateral inválido al comienzo | Entrar lentamente con odometría supervisada y usar pared derecha inicialmente |
| Giro 90° aparentemente correcto pero robot no quedaba paralelo | Diferencia entre giro relativo, error de rumbo físico y error del sensor | Separar ángulo de giro de control de recuperación posterior |
| Cambios bruscos cerca del centro | La corrección lateral requería una orientación transitoria | Disminuir rumbo objetivo mientras se aproxima al eje |
| Posibles datos de sensor irregulares | Lecturas puntuales inconsistentes | Ajuste de recta robusto, confirmaciones y verificación LiDAR–odometría |
| Uso del ancho previo para una sola pared | Sesgo si el ancho heredado era inexacto | Confirmar con dos paredes cuando se encuentren disponibles |

**Decisión de archivo:** `navegacion_l_integrada.py` y sus módulos originales permanecen como caso de regresión; no ejecutarlos simultáneamente con DFS.

---

## 4. Fase 3 — Intersección en T

### 4.1. Transferencia de lógica

Se reutilizó la aproximación de L, el giro controlado y la recuperación al nuevo ramal; el cambio geométrico fue la presencia de dos aperturas laterales. Se ensayó en `escenarios/interseccion_t.sdf`.

### 4.2. Evidencia de los CSV del proyecto

Los archivos `aproximacion_t_movimiento_20261130_154059.csv` y otros de la misma secuencia documentan paradas de aproximación, giro y recuperación. Por ejemplo, la primera parada alcanza un faltante de aproximadamente 0.0245 m según la última fila CSV. Los archivos con estados intermedios no deben tratarse como ensayos completos sin corroborar la salida de la consola.

### 4.3. Hallazgo de recuperación derecha

En una prueba inicial hacia la derecha, el ajuste LiDAR de pared perdió confianza tras comenzar la recuperación. El controlador detuvo el movimiento antes de colisionar. Se examinó la función de recta derecha (número de puntos, extensión longitudinal, dispersión, inclinación y rango de $d_R$). Se añadió diagnóstico específico de las causas posibles del rechazo sin relajar límites.

Una repetición pudo completar la recuperación derecha; junto a la izquierda, permitió avanzar con los ensayos completos de T. **El evento no fue demostrado como un bug determinista: hubo intermitencia de percepción en la transición geométrica.**

### 4.4. Resultados orientativos de ensayos conversacionales

- Primer ramal izquierdo recuperado tras avance desde el giro de alrededor de 0.699 m; pose en Gazebo cercana a $x=2.590$, $y=0.690$, yaw $1.55$ rad.
- Recuperación derecha repetida: entrada después de aproximadamente 0.476 m y recuperación terminada a aproximadamente 0.627 m.
- Los resultados de T se documentaron en archivos CSV; el inventario adjunto permite localizar los casos por hora y fecha.

### 4.5. Lección técnica

En vez de reducir umbrales ante un fallo aislado, **se investigó la condición geométrica que impedía estimar la pared**. Esa metodología debe continuar en DFS, donde surgirán más variaciones de geometría.

---

## 5. Fase 4 — Cruce de cuatro direcciones

### 5.1. Situaciones detectadas durante la construcción

| Hallazgo | Origen | Corrección aplicada |
|---|---|---|
| Faltaban dos paredes exteriores en el modelo + | Error geométrico del archivo SDF | Completar `exterior_norte` y `exterior_sur`; revisar visualmente Gazebo |
| El diagnóstico estático no veía bordes desde la posición inicial | El robot se encontraba demasiado lejos para observar transición fiable | Ensayos pasivos en posiciones intermedias y teleoperación, luego movimiento autónomo |
| Se observó `CANDIDATO` sin confirmar | Rachas insuficientes y entorno geométrico visible parcialmente | Exigir dos bordes compatibles y observaciones repetidas |
| Lectura frontal `inf` al empezar | La pared terminal no estaba dentro del alcance del LiDAR | No interpretar infinito como error; no depender de cierres frontales distantes para hallar centro |
| `PARADA DE SEGURIDAD: No hay lectura frontal interpretable` | Lógica frontal demasiado estricta ante espacio abierto | Tratar correctamente `inf` libre y conservar rechazo de valores realmente inválidos |
| `ModuleNotFoundError: recuperacion_cruce_cuatro_direcciones` | Faltaba un archivo importado en el directorio de ejecución | Verificar todas las dependencias y rutas; el script principal por sí solo no es autocontenido |
| Capturas con `suelo`, `frontal` o pared seleccionada | Se leían coordenadas de otro modelo | Seleccionar `burger` antes de afirmar posición final |

### 5.2. Deducciones mantenidas

Se medía $\widehat M$ mediante dos paredes, se conservaba la última estimación fiable, se proyectaban ambos bordes al marco odométrico, se comprobaba $|s_I-s_D|\le0.08$ m y **solo después** se tomaba el promedio para calcular el centro estimado sumando $\widehat M/2$.

### 5.3. Evidencias CSV extraídas del ZIP

- `diagnostico_cruce.csv`: incluye una fila final con estado `CRUCE_CONFIRMADO`, ancho congelado $0.80277846$ m, bordes $1.70565115$ y $1.71063914$ en su marco odométrico. Su diferencia es aproximadamente $0.00499$ m; el centro registrado es $2.10953438$.
- `aproximacion_cruce_movimiento_20261130_223104.csv`: contiene registros de `PARADA_CENTRO`, con faltante cercano a $0.024$ m.
- `aproximacion_cruce_movimiento_20261130_224122.csv` y `...224635.csv`: registran giros de ±90° en fases anteriores.
- Los CSV de finales de noviembre y del 1 de diciembre incluyen ensayos de seguimiento, retorno y velocidad, con un identificador cronológico por archivo. **Los últimos renglones pueden ser registros periódicos previos al fin del nodo**, por lo que no se debe inventar desde ellos una confirmación final no registrada.

### 5.4. Ensayos completos de izquierda, derecha y frente

En el controlador del cruce + se probaron las tres elecciones, con giro, recuperación y parada cerca de la pared. Los resultados comunicados durante la validación mostraron anchos próximos a 0.80 m y distancias frontales finales alrededor de 0.49 m, coherentes con el umbral geométrico.

---

## 6. Fase 5.1 — Giro autónomo de 180°

### Objetivo

Al reconocer una pared terminal, el robot debe detenerse, verificar el espacio, girar 180° con velocidad lineal cero y quedar listo para avanzar por el pasillo en sentido contrario.

### Resultados y correcciones

Un ensayo izquierdo registró rotación acumulada $179.026°$, error angular $0.934°$ y desplazamiento odométrico reportado $0.000$ m. Se acumuló la variación de yaw con `wrap` para evitar errores cuando el ángulo absoluto cruza $-\pi/\pi$.

**Límite:** el giro de 180° validado no implica por sí solo que el robot reconociera la intersección al regresar; esa tarea se probó en la fase 5.2.

---

## 7. Fase 5.2 — Regreso desde un ramal al centro

### 7.1. Resultados de las tres orientaciones (ensayos previos a la optimización final)

| Trayecto de regreso | Giro acumulado | Desplazamiento de regreso | Error Gazebo al centro nominal | Tipo de evidencia |
|---|---:|---:|---:|---|
| Izquierda | 179.095° | 2.410 m | 3.16 cm | Registros y captura conversacionales |
| Derecha | 179.118° | 2.427 m | 3.42 cm | Registros y captura conversacionales |
| Frente | 179.290° | 2.961 m | 1.47 cm | Registros y captura conversacionales |

La última prueba frontal se midió tras seleccionar `burger` correctamente, con pose $(2.608830,0.011741)$ y yaw $3.114420$ rad. Las tres ejecuciones finalizaron al reconocer el centro; **no se seleccionó automáticamente otra rama**.

### 7.2. Relevancia para DFS

Se validó movimiento inverso completo en cruce aislado: la navegación puede llegar al terminal, girar, regresar y detenerse en una intersección conocida. Quedaban pendientes identidad del nodo, historial de salidas y selección de la siguiente arista.

---

## 8. Fase 5.3 — Velocidad adaptativa, diagnóstico y corrección

### 8.1. Petición de optimización

Se decidió habilitar la consigna de **0.060 m/s (6 cm/s, no 0.60 m/s)** donde existieran dos paredes confiables y suficiente espacio para desacelerar. El nuevo perfil usa 0.060 / 0.040 / 0.020 / 0.012 m/s según distancia y confianza, sin acelerar durante los giros ni al cruzar una zona sin referencias.

### 8.2. Primera ejecución: mejora funcional, problema de rendimiento

El controlador nuevo recorrió izquierda y volvió, pero en un ensayo el tiempo fue alrededor de 301.9 s, frente a una velocidad efectiva durante retorno inferior a la ordenada. Esta observación motivó medición independiente; **no se aumentó directamente la consigna para compensar la lentitud**.

### 8.3. Hipótesis consideradas

1. Gazebo podría avanzar más lento que el reloj real (RTF reducido).
2. La odometría podría proyectarse sobre un eje incorrecto.
3. El robot simulado podría recibir órdenes duplicadas o contradictorias.
4. El controlador podría limitar internamente la velocidad.

La ejecución de diagnóstico descartó un RTF reducido como causa principal, ya que se observaron valores próximos a 0.98–0.99, mientras $v_{\mathrm{odom}}$ sí estaba por debajo de la consigna en el tramo problemático.

### 8.4. Error encontrado y solución

En la función de control de regreso había **una publicación de parada con valores por defecto y luego una publicación con la velocidad calculada en un mismo ciclo**. Esto causaba aproximadamente 40 mensajes `/cmd_vel` por segundo en los tramos de regreso, frente a los 20 Hz normales.

La corrección de fase 5.3.1 consistió en **suprimir la orden de parada incondicional dentro de los estados activos**, manteniendo el comando cero en estados de parada y fallos. No se modificaron las tolerancias geométricas ni la política de velocidad.

### 8.5. Pruebas finales de fase 5.3.1

| Dirección | Error final de posición Gazebo | Resultado de navegación | Evidencia |
|---|---:|---|---|
| Izquierda | 2.24 cm | Ida, giro 180° y retorno completados | Registro y captura compartidos |
| Derecha | 2.85 cm | Ida, giro 180° y retorno completados | Registro y captura compartidos |
| Frente | 2.17 cm | Ida, giro 180° y retorno completados | Log de controlador y diagnóstico pasivo de 2026-12-01 |

La fila final frontal se basa en pose Gazebo $x=2.621650$, $y=-0.000606$, yaw $3.140610$ rad. El giro acumulado reportado fue $179.026°$, el recorrido de vuelta $3.123$ m y el faltante odométrico $0.025$ m. La distancia entre pose y centro nominal $(2.600,0)$ es de aproximadamente $2.17$ cm; el error angular respecto a $180°$ es de aproximadamente $0.056°$.

### 8.6. Comprobación independiente de la velocidad frontal

En el diagnóstico de fecha 2026-12-01 se observó:

| Ventana | $v_{cmd}$ | $v_{odom}$ | RTF | Mensajes en ~5 s |
|---|---:|---:|---:|---:|
| Ida rápida | 0.060 | 0.060 | ~0.98 | ~100 |
| Ramal frontal rápido | 0.060 | 0.060 | ~0.98 | ~100 |
| Regreso rápido | 0.060 | 0.060 | ~0.98 | ~100 |
| Giro 180° (traslación nula) | 0.000 | 0.000 | ~0.98 | ~200 |

**Nota técnica importante:** los ~200 mensajes en la ventana de giro de 180° no demuestran el retorno del fallo, porque ahí la velocidad lineal es cero y la salida en el log indica `GIRANDO_180`. La condición relevante es que los **estados de traslación** vuelven a ~100 mensajes/5 s y velocidad medida igual a ordenada. No mezclar frecuencia de la maniobra de giro con frecuencia de seguimiento rectilíneo.

### 8.7. Error secundario del diagnóstico

Al interrumpir `diagnostico_tiempo_velocidad.py` con `Ctrl+C` se obtuvo `RCLError: rcl_shutdown already called`. La causa es un doble cierre de contexto ROS 2. **Solución propuesta:** asegurar que se llama `shutdown()` como máximo una vez, por ejemplo comprobando `rclpy.ok()` en el `finally`. No se modificó el código original en esta entrega; el error no explica la dinámica del robot.

---

## 9. Matriz de cambios y decisiones que deben conservarse

| Necesidad | Solución elegida | Beneficio para DFS | ¿Se puede alterar sin ensayo? |
|---|---|---|---|
| Percepción lateral variable | Filtrado, estimación bilateral, ancho congelado | Menos falsas ramas | No |
| Apertura sin pared final visible | Detectar borde por transición de rayos y proyectarlo | Cruces con corredor largo | No |
| Bordes asimétricos | Verificar tolerancia y luego promediar | Centro estable | No |
| Zona abierta sin pared | Odometría temporal con distancia máxima | Cruzar centro sin adivinar | No |
| Giro cercano a pared | Verificación de espacio y $v=0$ | Maniobras seguras | No |
| Reaparición irregular de pared | Recuperación con estados y confirmación múltiple | Reconquistar eje | No |
| Callejón sin salida | Umbral frontal y giro 180° | Retroceso DFS | No |
| Retorno al cruce | Detectar bordes otra vez, no memorizar distancia fija | Generalización a corredores distintos | No |
| Pasillo de dos paredes | 0.060 m/s si fiable, reducción progresiva | Menor tiempo exploratorio | No |
| Comandos contradictorios | Una publicación útil por ciclo de traslación | Velocidad estable | No |

## 10. Estado de madurez por fase

| Fase | Estado observado | Evidencia | Limitación principal |
|---|---|---|---|
| F1: pasillo | Validación experimental | Informe matemático, pruebas de frenado y poses | No todas las perturbaciones posibles |
| F2: L | Validación funcional | CSV, informe, ensayos de giro/recuperación | Un tipo de geometría nominal |
| F3: T | Validación funcional en ambos sentidos | CSV y logs de ramales | Intermitencia de ajuste de pared requiere regresión |
| F4: + | Validación funcional en tres salidas | CSV y capturas de escenarios | Una sola intersección por ensayo |
| F5.1: giro 180 | Validación funcional | Log y captura | No es por sí solo DFS |
| F5.2: retorno | Validación funcional en tres salidas | Logs y poses | Sin asociación de nodos |
| F5.3.1: velocidad | Validación funcional optimizada en tres salidas | Diagnóstico de velocidad y poses | Falta repetición estadística y múltiples cruces |
| F6: DFS | **No implementada** | Sin ejecución registrada | Grafo, memoria, selección, backtracking multietapa |

## 11. Protocolo recomendado para las próximas ejecuciones

Registrar por experimento: identificador, versión/commit exacto, escenario, dirección, rumbo del giro 180°, ancho detectado, bordes estimados, centro odométrico, pose final Gazebo sin edición, error al centro nominal, giro relativo y error angular, velocidades ordenada/odometría, frecuencia `/cmd_vel`, RTF, estados, causa de parada y CSV original. Repetir cada combinación suficientes veces para evaluar variabilidad antes de declarar un desempeño robusto.

### Formato mínimo de bitácora experimental (copiar en cada nueva sesión)

```markdown
### Ensayo AAAA-MM-DD_HHMM / Escenario X / Versión COMMIT
- Objetivo:
- Estado inicial Gazebo (x, y, yaw):
- Parámetros de velocidad y seguridad:
- Archivo CSV:
- Secuencia de estados:
- Ancho y bordes detectados:
- Giro y recuperación:
- Retorno y centro estimado:
- Pose final Gazebo (x, y, yaw):
- Error al centro nominal:
- Velocidad comandada/medida y RTF:
- Errores, avisos y paradas:
- Decisión: conservar / revisar / repetir
```

## 12. Conclusión

Se ha terminado **la base de maniobras de movimiento requerida para iniciar DFS** en los escenarios ensayados. La fase posterior no consiste en volver a deducir la ley de control, sino en organizar estas capacidades con un planificador topológico que recuerde nodos, aristas y el camino padre. Deben conservarse los controladores validados hasta terminar la refactorización y las pruebas de regresión. Esta documentación separa las fórmulas probadas, las decisiones históricas y las hipótesis todavía pendientes.
