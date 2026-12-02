# Integración inicial de DFS — navegación autónoma

## Alcance de esta entrega

El módulo `navegacion_autonoma/planificacion/dfs_topologico.py` implementa una
**lógica de decisión DFS aislada de ROS**. No se ha modificado ningún controlador
validado ni se ha conectado el planificador a `/cmd_vel`.

- `llegada(id_nodo, salidas, salida_regreso)`: recibe la llegada validada a un
  cruce o extremo, su identificación estable y sus ramales reales.
- `decidir()`: devuelve `explorar`, `retroceder`, `retornar_ciclo` o `completado`.
- Se requiere completar físicamente la acción antes de registrar otra llegada.
- Las etiquetas de las salidas son **locales al nodo y estables entre visitas**.
  La salida usada para regresar se determina según la orientación del robot al llegar.

## Pruebas ejecutadas

```bash
python -m unittest discover -s navegacion_autonoma/planificacion/tests -v
```

Se prueban: dos ramas con retroceso; reconocimiento de un ciclo; rechazo de una
segunda decisión sin llegada; y rechazo de identidad topológica inconsistente.

## Pendiente antes de conectar a Gazebo

1. Definir cómo identificar de forma fiable **el mismo cruce** en visitas
   sucesivas; el detector geométrico actual reconoce un cruce, pero no determina
   automáticamente su identidad topológica en un laberinto con varios cruces.
2. Convertir una salida DFS en una maniobra relativa segura (izquierda, frente,
   derecha o retroceso) según el rumbo del robot.
3. Transformar la finalización de `RETORNO_PARADA_CENTRO` en un evento de
   llegada del coordinador **solo después de las verificaciones de seguridad**.
   El controlador actual invoca `super().terminar(...)` en esa etapa y detiene
   el nodo; todavía no permite ejecutar múltiples visitas en una misma sesión.
4. Adaptar el límite de desplazamiento `MAX_RETORNO = 4.20` y demás guardas a
   cada tramo planificado, sin desactivar protecciones.
5. Probar primero en simulación sin movimiento, después con el mundo de cruce
   único y, posteriormente, con un laberinto con varias intersecciones.

**Nunca usar decisiones DFS directamente para publicar movimiento.** El
controlador de navegación debe autorizar y verificar cada maniobra.
