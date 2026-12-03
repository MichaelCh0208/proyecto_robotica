# Convenciones Markdown

Estas convenciones mantienen la documentación legible en GitHub y Obsidian.

## Matemáticas

- Usa `$...$` para fórmulas en línea y bloques `$$` emparejados para fórmulas destacadas.
- Escribe nombres de funciones con `\mathrm{...}` (por ejemplo, `\mathrm{atan2}` o `\mathrm{wrap}`).
- Para llaves visibles de conjuntos o agrupaciones, usa `\lbrace` y `\rbrace`; si deben ajustarse al contenido, usa `\left\lbrace ... \right\rbrace`. Evita `\{` y `\}` en matemáticas: Markdown puede interpretar la barra inversa como un escape de puntuación y consumirla.
- Usa `\lvert` y `\rvert` para valor absoluto, `\lVert` y `\rVert` para normas, y `\mid` para condiciones. En tablas evita barras verticales sin escapar, porque Markdown las interpreta como separadores de columna.
- Mantén balanceados `{}`, `\lbrace`/`\rbrace`, `\left`/`\right` y los entornos `\begin{...}`/`\end{...}`. Conserva `\boxed{...}` si no hay un conflicto de renderizado comprobado; revisa sus delimitadores visibles internos sin eliminar el recuadro.
- En tablas usa expresiones matemáticas inline completas; deja los bloques `$$...$$` fuera de las filas. Sustituye barras verticales internas por `\lvert`, `\rvert` o `\mid` para evitar columnas accidentales.
- La validación estática detecta errores comunes, pero no garantiza reproducir todas las restricciones ni el renderizador matemático de GitHub.

## Enlaces, imágenes y tablas

- Usa enlaces Markdown relativos a archivos del repositorio. Evita enlaces wiki de doble corchete y rutas absolutas del equipo local.
- Conserva las imágenes y videos existentes. Para videos de YouTube, enlaza una miniatura con Markdown estándar.
- Todas las filas de una tabla deben tener la misma cantidad de columnas que la fila separadora. Escapa las barras literales de texto o fórmulas.

## Código y validación

- Cierra todos los bloques de código con el mismo delimitador con el que se abrieron.
- Antes de enviar cambios, ejecuta `python3 herramientas/validar_markdown.py` y `git diff --check`.
- El hook versionado está en `.githooks/pre-push`. Para usarlo localmente, configura una vez `git config core.hooksPath .githooks`; esta configuración no se activa automáticamente en el repositorio.
