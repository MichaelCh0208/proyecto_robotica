# Paso 14.3C — Corrección del estimador angular posterior a N0

## Evidencia que motivó el cambio

En el diagnóstico se midieron `e_y≈0.0063 m` y `e_theta≈44.24°`. Los rayos a 120° y 240° devolvieron ~1.7 m, aunque los sectores delanteros y laterales confirmaron distancias a las paredes próximas ~0.40 m. Por ello **no es válido suponer que 60° y 120° interceptan la misma pared** al salir de un cruce.

## Contenido

- `navegacion_autonoma/planificacion/estimador_paredes_n0_dfs.py`: función puramente geométrica `estimar_errores_paredes(scan)`, sin ROS ni publicación de movimiento.
- `navegacion_autonoma/planificacion/seguimiento_pasillo_n0_dfs.py`: versión del controlador del paso 14.3B que utiliza el nuevo estimador en modo pasivo y activo.
- `navegacion_autonoma/planificacion/tests/test_estimador_paredes_n0_dfs.py`: pruebas sintéticas geométricas; también se incluye el test original del controlador.

## Criterio

Se convierten los rayos válidos de 45–90° (izquierda) y 270–315° (derecha) en puntos `(x,y)`, seleccionando proximidad lateral coherente con el ancho nominal. Se estiman **dos rectas por separado** mediante mediana de pendientes Theil–Sen, con filtros de cantidad, extensión longitudinal, residuos e inclinación. La orientación solo se acepta si ambas rectas coinciden dentro de 5°. Si no se cumplen los filtros, la función devuelve `None`, y el controlador rechaza el movimiento en vez de utilizar una estimación no verificada.

Las ventanas angulares y sus umbrales son **experimentales para el corredor después de N0**; no se deben usar como solución universal de localización. El control proporcional y los límites de seguridad originales permanecen. No se crea un nodo `N1` ni una arista DFS.

## Instalar

Extraer ZIP desde la raíz del repositorio, preservando rutas. Esto reemplaza **solo el adaptador del paso 14.3B** y añade el estimador/test; no reemplaza `control_pasillo.py` de fase 1 ni la recuperación de fase 4.4.

```bash
cd ~/Documentos/GitHub/Personal/proyecto_robotica
python3 -m py_compile navegacion_autonoma/planificacion/{estimador_paredes_n0_dfs,seguimiento_pasillo_n0_dfs}.py
python3 -m unittest discover -s navegacion_autonoma/planificacion/tests -p 'test_*.py' -v
```

## Diagnóstico PASIVO con el robot detenido

Con Gazebo y los puentes `/scan`, `/odom` disponibles, **sin otro controlador activo**:

```bash
source /opt/ros/jazzy/setup.bash
python3 navegacion_autonoma/planificacion/seguimiento_pasillo_n0_dfs.py \
  --diagnostico \
  --sesion laberinto-005 \
  --salida resultados_dfs_ejemplo/seguimiento_n0_005_diagnostico_C.json \
  --max-segundos 10
```

**No ejecutar `--mover` todavía**. El diagnóstico debe generar `diagnostico_pasivo_correcto` con `ultima_evaluacion.et_rad` dentro del límite; de lo contrario, revisar el fallo en vez de relajar tolerancias. Confirmar que no se reinició Gazebo ni se cambió manualmente la posición durante la sesión.

## Limitaciones

- No es un algoritmo general de SLAM ni una garantía de seguridad para hardware real.
- Un segmento compatible en cada lado no demuestra la ausencia de entradas laterales distantes ni de paredes frontales no observadas.
- Este módulo conserva los mecanismos de parada del paso 14.3B y el modo diagnóstico **no publica velocidades**.
- El mundo tiene que conservar ancho de pasillo y disposición adecuados a los filtros experimentales.
