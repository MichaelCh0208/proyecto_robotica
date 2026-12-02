# Auditoría de archivos y arquitectura propuesta para integrar DFS

> **Estado:** propuesta de organización, no modificación ejecutada del código.  
> **Fuente primaria:** archivo `proyecto_robotica.zip` entregado el 1 de diciembre de 2026.  
> **Alcance:** navegación del TurtleBot3 Burger en ROS 2 Jazzy / Gazebo Harmonic. No incluye una ejecución de DFS, porque todavía no se ha implementado.

## 1. Resultado de la auditoría

El repositorio contiene **algoritmos con valor diferente**: módulos geométricos, nodos experimentales progresivos, controladores integrados, diagnósticos, copias históricas y evidencias CSV. Su mera presencia no indica que deban ejecutarse simultáneamente.

Se hallaron un informe analítico definitivo de fase 1 (`Informe_Fase_1_Definitivo/Fase_1_Analisis_y_Deducciones.md`), un reporte experimental de fases 1 y 2 y numerosas evidencias de los ensayos. **No se recomienda sustituir estas fuentes**: los documentos de esta entrega funcionan como síntesis transversal y trazabilidad para fases 1–5.

**Decisión:** crear una nueva capa de exploración y unificar gradualmente el control bajo una única autoridad para `/cmd_vel`, conservando una copia funcional de `retorno_al_cruce_optimizado.py` como patrón de regresión.

## 2. Clasificación exacta de los archivos que deben conservarse

| Clase | Archivo actual relativo a `navegacion_autonoma/` | Decisión | Función |
|---|---|---|---|
| Referencia funcional principal | `retorno_al_cruce_optimizado.py` | **Mantener intacto** | Ensayo completo ida→pared→180°→regreso al centro; política de velocidad de fase 5.3 |
| Dependencia actual | `giro_retorno_180_cruce.py` | Mantener | Giro 180°, validación de espacio y progresión angular |
| Dependencia actual | `ensayo_velocidad_cruce_cuatro_direcciones.py` | Mantener | Perfil adaptativo de recorrido y seguimiento; clase usada por giro 180° |
| Dependencia actual | `aproximacion_cruce_cuatro_direcciones.py` | Mantener | Detección, centro, aproximación y nodo ROS base |
| Dependencia actual | `giro_cruce_cuatro_direcciones.py` | Mantener | Giro ±90° y comprobaciones |
| Dependencia actual | `recuperacion_cruce_cuatro_direcciones.py` | Mantener | Entrada a ramal, recuperación y pausa por referencia |
| Dependencia / referencia | `seguimiento_final_cruce_cuatro_direcciones.py` | Mantener | Seguimiento terminal y política de parada heredada |
| Utilidad geométrica | `soporte_integracion/geometria_cruce.py` | **Reutilizar** | Rayos, referencias laterales, borde próximo, proyección, frontal, yaw |
| Utilidad LiDAR-control | `soporte_integracion/recuperacion_pasillo_l_v2.py` | **Reutilizar** | Ajuste de paredes, comprobación bilateral y recuperación |
| Geometría/control | `geometria_l.py` | **Reutilizar con cuidado** | Funciones angulares y geometría; contiene constantes de escenario en L que no deben convertirse en supuestos del laberinto general |
| Detector histórico | `soporte_integracion/detector_aperturas_v2.py` | Conservar | Percepción desarrollada en L/T; útil en regresión y eventual extractor genérico |
| Control histórico L | `navegacion_l_integrada.py` | Conservar en archivo histórico | Caso de regresión L, no ejecución simultánea con controlador DFS |
| Control histórico T | `seguimiento_final_interseccion_t.py` | Conservar en archivo histórico | Caso T, incluye avance hasta pared |
| Control histórico T | `aproximacion_interseccion_t.py`, `giro_interseccion_t.py`, `recuperacion_interseccion_t.py` | Conservar | Evidencias de construcción por fases |
| Base de retorno anterior | `retorno_al_cruce.py` | Conservar en archivo histórico | Referencia preoptimización |
| Diagnósticos | `diagnostico_interseccion_t.py`, `diagnostico_cruce_cuatro_direcciones.py`, `diagnostico_tiempo_velocidad.py` | Conservar en `tests/diagnosticos/` | No ejecutar como controladores de movimiento |
| Pruebas | `test_geometria_cruce.py`, `prueba_giro_90.py` | Conservar | Pruebas unitarias / experimentales |
| Escenarios | `escenarios/esquina_l.sdf`, `escenarios/interseccion_t.sdf`, `escenarios/cruce_cuatro_direcciones.sdf` | Conservar | Tres familias de regresión |
| Generador | `../generador_laberinto/generar_laberinto.py` | Conservar en su subsistema | Escenarios, sin mezclar con decisiones DFS |

**Precisión:** el controlador actual sigue una cadena de herencia de clases; los componentes anteriores son dependencias de ejecución, no solo documentos históricos. Antes de moverlos hay que reemplazar importaciones y verificar pruebas.

## 3. Qué no debe migrar a la carpeta de código de producción

- `*.zip` históricos: conservar una copia fuera de los scripts activos. No incluirlos en `src/`.
- `__pycache__/` y `*.pyc`: son artefactos regenerables; excluir con `.gitignore`.
- `resultados_fase2/*.csv` y `resultados_intersecciones/*.csv`: son **evidencia**, no código. Organizar por fase y ensayo sin perder fecha original.
- Carpetas `Integracion_Fase2_L_parada_final/`, `navegacion_autonoma/navegacion_autonoma/`, `Fase2_Aproximacion_L/`: contienen copias internas y entregas temporales. **No borrar hasta comparar hash/importaciones**. El inventario CSV adjunto identifica duplicados de contenido.
- `.git/` dentro de respaldos ZIP: no copiar al nuevo árbol documental; preservar Git en el repositorio real.

## 4. Problema arquitectónico que debemos resolver

En el código actual, una clase de alto nivel hereda de otra creada para una fase anterior. Por ejemplo, `RetornoAlCruce` hereda indirectamente los componentes de aproximación, giro y seguimiento. Esto permitió validar rápido por incrementos, pero **acopla las fases entre sí y dificulta que DFS solicite una maniobra individual desde cualquier intersección**. También existe modificación temporal de variables globales de velocidad del módulo de aproximación.

Para DFS necesitamos una interfaz estable, sin que la capa de decisiones conozca fórmulas LiDAR, tópicos ni temporizadores.

## 5. Arquitectura destino (propuesta, no implementada)

```text
proyecto_robotica/
├── README.md
├── generador_laberinto/
├── navegacion_autonoma/
│   ├── escenarios/                         # mundos L, T, + y futuro laberinto
│   ├── navegacion_dfs/                      # paquete nuevo; NO reemplaza versión validada
│   │   ├── __init__.py
│   │   ├── nodo_navegacion.py              # único orquestador ROS 2 y dueño de /cmd_vel
│   │   ├── estado_robot.py                 # odom, scan, estimaciones y confianza
│   │   ├── percepcion/
│   │   │   ├── lidar_paredes.py
│   │   │   ├── detector_intersecciones.py
│   │   │   └── geometria.py
│   │   ├── movimiento/
│   │   │   ├── seguimiento_pasillo.py
│   │   │   ├── aproximacion_centro.py
│   │   │   ├── giro.py                     # ±90°, 180°
│   │   │   ├── recuperacion.py
│   │   │   └── parada_segura.py
│   │   ├── exploracion/
│   │   │   ├── grafo.py
│   │   │   ├── dfs.py
│   │   │   └── plan_de_retorno.py
│   │   └── parametros.py
│   ├── tests/
│   │   ├── unitarios/
│   │   ├── diagnosticos/
│   │   └── regresion_escenarios/
│   ├── evidencia/
│   │   ├── fase_01/ ... fase_05/
│   └── historico_controladores/             # SOLO después de refactorizar
└── documentacion/
    ├── 00_Clasificacion_y_Arquitectura_DFS.md
    ├── 01_Deducciones_Matematicas_Fases_1_a_5.md
    └── 02_Analisis_Experimental_Cambios_y_Errores.md
```

Los nombres en `navegacion_dfs/` son **nombres propuestos de módulos nuevos**, no archivos existentes. No se han movido scripts ni creado todavía controladores productivos DFS.

## 6. Separación de responsabilidades

| Componente | Entrada | Salida | Prohibición clave |
|---|---|---|---|
| Percepción | `/scan`, `/odom` | ancho confiable, paredes, bordes, cruces, obstáculos | No publicar `/cmd_vel` |
| Localización local | odometría y geometría LiDAR | pose relativa, rumbo, distancia al centro | No decidir rama DFS |
| Control de movimiento | meta de maniobra, geometría fiable | consigna `(v, ω)`, estado de maniobra | No elegir la siguiente rama |
| Supervisor de seguridad | distancias, antigüedad, coherencia, comandos | habilitar, frenar o detener | No delegar parada a DFS |
| Explorador DFS | grafo y conexiones confirmadas | siguiente dirección o retroceso | No generar directamente `TwistStamped` |
| Coordinador ROS | eventos y estados de los módulos | única publicación `/cmd_vel` | No tener dos publicadores de movimiento |

### Contrato recomendado de las maniobras

Cada maniobra recibe una **orden** (`SEGUIR_HASTA_EVENTO`, `APROXIMAR_CENTRO`, `GIRAR_IZQUIERDA`, `GIRAR_DERECHA`, `GIRAR_180`, `RECUPERAR_PASILLO`, `RETORNAR_AL_PADRE`) y responde `EN_CURSO`, `EXITO`, `FALLO_SEGURO` y metadatos (pose, error, evidencias). Estas etiquetas son propuestas, no nombres de funciones verificadas del código actual.

## 7. Interacción con DFS

```mermaid
flowchart TD
  A[Inicializar percepción y referencia de rumbo] --> B[Detectar próximo evento geométrico]
  B --> C{¿Cruce confirmado?}
  C -->|Sí| D[Detener cerca del centro]
  D --> E[Identificar nodo y salidas disponibles]
  E --> F{¿Hay salida sin explorar?}
  F -->|Sí| G[Marcar arista elegida y guardar retorno]
  G --> H[Girar o seguir frente; recuperar paredes]
  H --> B
  F -->|No| I{¿Existe nodo padre?}
  I -->|Sí| J[Orientar hacia padre y retroceder]
  J --> B
  I -->|No| K[Exploración terminada]
  C -->|No: pared terminal| L[Registrar callejón sin salida]
  L --> M[Girar 180 grados, si es seguro]
  M --> J
  C -->|No: pasillo| N[Seguimiento de pasillo]
  N --> B
```

**Advertencia topológica:** volver a un cruce no significa que se haya identificado inequívocamente. Es preciso un mecanismo de asociación de nodos: pose odométrica dentro de tolerancias, orientación discreta, conectividad conocida y revalidación LiDAR. Un DFS ingenuo sin esa asociación puede duplicar nodos y entrar en bucles.

## 8. Información que DFS debe conservar

Para cada nodo: identificador interno, posición estimada y margen de incertidumbre, dirección de llegada, salidas observadas en un marco cardinal/local, estado de cada salida (`DESCONOCIDA`, `PENDIENTE`, `EN_CURSO`, `EXPLORADA`, `BLOQUEADA`), padre DFS y evidencia de detección. Para cada arista: origen, destino, dirección, estado, distancia aproximada, si es reversible y observaciones de retorno.

Para cada movimiento: estado de maniobra, última referencia de ancho confiable, orientación de referencia, historia de estimaciones, causas de detención y sello temporal. El mapa **topológico** no requiere un mapa métrico perfecto, pero sí consistencia de identidades y de relaciones entre nodos.

## 9. Ruta de implementación y validación

1. **Congelar el punto de partida:** crear etiqueta o commit de la versión actual que supera las pruebas L/T/+ y copia inmutable del controlador 5.3.1.
2. **Extraer funciones puras y probarlas:** fórmulas LiDAR, clasificación de bordes, estimación de ancho, giro y políticas de velocidad.
3. **Aislar un único publicador:** control por estados / comandos, sin herencia entre fases y sin escrituras globales de consignas.
4. **Ensayo de regresión:** ida, giro, seguimiento, pared, 180° y retorno en izquierda/derecha/frente; mismo protocolo y CSV.
5. **Añadir representación de grafo y DFS sin mover el robot:** simulador topológico de 1 a N cruces y callejones.
6. **Integrar DFS en Gazebo:** comenzar con cruz aislada, luego dos intersecciones conectadas, ciclos, T y L, y laberinto generado.
7. **Validar seguridad y recuperación ante fallos:** no limitarse a ensayos nominales; registrar abortos por datos obsoletos, referencias inconsistentes y colisión potencial.

## 10. Criterios mínimos para considerar integrada la navegación DFS

- Ningún comando de movimiento aparece desde más de un controlador autónomo al mismo tiempo.
- Todas las maniobras terminan con resultado explícito, no solo con una posición visual aproximada.
- La exploración no repite indefinidamente la misma arista ni pierde el padre del nodo.
- Cruces con salidas hacia atrás se interpretan respecto al rumbo actual, no como «izquierda del mundo».
- La pausa por fallo de percepción impide continuar hasta revalidar la geometría.
- El retorno a nodo conocido tolera errores acumulados y verifica conectividad antes de decidir.
- Se conserva un conjunto reproducible de pruebas y archivos CSV por fase.

## 11. Observación de seguridad documental

En este proyecto **separar «validado en un ensayo» de «demostrado robusto» es obligatorio**. Las capturas de Gazebo y CSV respaldan pruebas concretas, no garantías universales. No modificar los módulos que funcionan en la rama principal antes de comparar resultados de regresión.

## 12. Fuentes exactas para auditoría

- Scripts y clases identificados directamente en `proyecto_robotica.zip`.
- `navegacion_autonoma/Informe_Fase_1_Definitivo/Fase_1_Analisis_y_Deducciones.md`.
- `navegacion_autonoma/Reporte_Experimental_Navegacion_Autonoma_Fases_1_y_2.md`.
- CSV de `resultados_fase2/` y `resultados_intersecciones/` inventariados en `inventario/inventario_evidencias_csv.csv`.
- Registros de fase 5.3.1 entregados en la conversación y evaluados como ensayos independientes.
