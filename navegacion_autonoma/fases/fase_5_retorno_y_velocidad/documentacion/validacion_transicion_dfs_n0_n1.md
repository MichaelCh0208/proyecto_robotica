# Validación de la primera transición DFS N0 → N1

## Ensayo activo 3

Sesión `5918ceb7d45d4bf093009f6364f890a2` en el escenario `cruce_dfs_transicion_corta.sdf`.

### Mediciones observadas

- El reconocimiento de N0 alcanzó una racha 5/5.
- El robot salió del cruce, recuperó las referencias laterales y transfirió el control a `SeguimientoPasilloCore`.
- Se registraron dos recuperaciones geométricas por `pared_derecha_residuo_excesivo`, de aproximadamente 1.0 y 1.2 s.
- El informe registró una solicitud de parada terminal 83.09 s después del reconocimiento de N0.
- Pose terminal observada: x=3.878050 m, y=0.001582 m, yaw=−0.018374 rad.
- El informe final fue `completado`, motivo `llegada_validada_y_confirmada`, con una llegada confirmada al nodo `terminal-5918ceb7d45d`.

### Valores calculados a partir de las observaciones y del escenario

- Tomando la pose inicial de N0 x≈2.59 m, y≈0 m, yaw≈0, el desplazamiento longitudinal es aproximadamente 1.288 m.
- Para la pared terminal en x≈4.40 m, la separación longitudinal del centro del robot es aproximadamente 0.522 m.
- La velocidad solicitada cambió entre 0.030 y 0.015 m/s durante el seguimiento. Estos son valores registrados, no una medición de velocidad física independiente.

### Conclusión y alcance

El ensayo valida una transición activa N0→N1 con salida del cruce, recuperación de paredes, seguimiento, parada y confirmación transaccional. No valida el retorno N1→N0, una segunda transición ni el perfil rápido de 0.060 m/s.

## Correcciones de integración asentadas durante los ensayos

1. El reconocimiento de N0 usa evidencia geométrica de cruce desde el centro y distingue ausencia de retorno, mediciones inválidas y aperturas.
2. El centrado se evalúa en el marco del robot, conservando por separado las coordenadas del LiDAR y del robot para evitar aplicar dos veces el extrínseco.
3. El estado propio del ejecutor ROS se llama `ejecutor_dfs` para no colisionar con `Node.executor`.
4. La parada posterior a fallos tiene plazo de verificación; su vencimiento bloquea la transacción y no equivale a reposo confirmado.
5. El consumidor del adaptador desempaqueta `((v, w), finished)`.
6. Una excepción inesperada bloquea nuevos movimientos, inicia fallo y parada, conserva la causa original y no confirma llegada.
7. La salida desde el centro y recuperación lateral se integran dentro de la misma transición DFS antes de transferir al núcleo de seguimiento.
8. El logger ROS usa puntos de llamada independientes para cada severidad, evitando cambiar el nivel desde un mismo punto de llamada.

## Verificación offline

- Planificación DFS: 408 pruebas exitosas.
- Integrador de laberintos: 8 pruebas exitosas.
- Gazebo y publicación en `/cmd_vel`: no se iniciaron durante esta verificación.

## Velocidad rápida: estado de seguridad

El controlador compartido conserva 0.030 m/s como avance y 0.015 m/s como precaución frontal. La evidencia de Fase 5 ofrece criterios geométricos útiles, pero el repositorio no contiene una medición validada del retardo extremo a extremo ni de la desaceleración física del TurtleBot3 bajo el puente de movimiento usado por DFS. Por tanto, este ensayo no justifica todavía autorizar 0.060 m/s en el ejecutor DFS.

Para evaluar la desigualdad `d ≥ v·t_reacción + v²/(2·a_frenado) + margen` faltan mediciones repetidas de: periodo efectivo del LiDAR, latencia desde scan hasta comando aplicado, latencia del puente/controlador, desaceleración mínima observada al ordenar 0.030→0.015 y 0.015→0, distancia recorrida hasta reposo, y dispersión de esas medidas. Hasta obtenerlas, mantener el perfil convencional.

