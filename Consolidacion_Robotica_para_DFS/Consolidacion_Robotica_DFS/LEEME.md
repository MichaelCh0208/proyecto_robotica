# Consolidación documental para DFS — Proyecto de Robótica

Esta entrega **no modifica ni reemplaza** los programas del proyecto original. Reúne un análisis de arquitectura, las deducciones matemáticas por fases y un registro consolidado de resultados, problemas y soluciones, más inventarios verificables del ZIP.

## Contenido

- `documentacion/00_Clasificacion_y_Arquitectura_DFS.md`: clasificación de los programas existentes y arquitectura objetivo DFS.
- `documentacion/01_Deducciones_Matematicas_Fases_1_a_5.md`: ecuaciones, deducciones, hipótesis y trazabilidad fase por fase.
- `documentacion/02_Analisis_Experimental_Cambios_y_Errores.md`: resultados, errores, cambios y resolución fase por fase.
- `inventario/inventario_python.csv`: relación de archivos Python encontrados, clasificación, tamaño y hashes para verificar duplicados.
- `inventario/inventario_evidencias_csv.csv`: inventario de registros CSV y de los estados que contienen.

## Integración segura en Git

Copiar solo `documentacion/` e `inventario/` dentro de `proyecto_robotica/` (o renombrarlas a `docs/` y `inventario/`). No borrar los archivos originales ni mover dependencias actuales sin pruebas. Los documentos utilizan Markdown y LaTeX matemático compatible con GitHub/Obsidian. Las rutas de fuentes citadas se refieren al ZIP original que conserva el usuario.

## Limitación

La clasificación es una auditoría estática de un ZIP, no una prueba integral de importaciones o una ejecución ROS 2 en este entorno. Las pruebas de las fases 4–5 se describen según logs y capturas de la conversación, mientras los CSV históricos proceden del ZIP.
