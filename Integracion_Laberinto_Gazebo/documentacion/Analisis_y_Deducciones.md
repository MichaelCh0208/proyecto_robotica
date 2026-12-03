# Análisis y deducciones geométricas

La matriz usa 1 para pared, 0 para espacio libre. Cada índice par corresponde a una banda de grosor e=0.20 m y cada impar a una banda de ancho a=0.80 m. Para n índices, el borde acumulado B(k)=floor(k/2)(a+e)+(k mod 2)e, k=0,…,n. Los centros de las celdas lógicas quedan separados 1 m. Para una matriz de R×C, W=B(C), H=B(R). El origen del mundo está en la esquina inferior izquierda; las filas crecen en dirección −Y.

Un rectángulo de pared (i,j,h,w) ocupa los índices de fila [i,i+h) y columna [j,j+w). Sus dimensiones son Lx=B(j+w)−B(j), Ly=B(i+h)−B(i), Lz=altura de pared. Centro: x=(B(j)+B(j+w))/2, y=H−(B(i)+B(i+h))/2, z=Lz/2. Cada visual y collision usa exactamente la misma caja y pose.

La partición recorre las paredes por filas. En cada celda pendiente, examina las extensiones hacia abajo y hacia la derecha, escogiendo el rectángulo con mayor número de celdas no cubiertas. En empates conserva la primera opción. Marca esas celdas y continúa. Por construcción, los rectángulos no se superponen en sus interiores ni invaden celdas libres; las pruebas reconstruyen la matriz original contando cada celda cubierta. No se afirma optimalidad global.

Las coordenadas de entrada y salida deben pertenecer a bordes abiertos, no esquinas, y a bandas impares para que tengan ancho libre a. Se verifica conectividad de todos los ceros y ausencia de otros puertos de borde. Un puerto incompatible no se ensancha silenciosamente, porque ello modificaría la matriz fuente.

El robot se coloca 0.50 m fuera del borde, alineado con la abertura, en una zona nominalmente libre con suelo extendido. El yaw es 0 al oeste, π al este, −π/2 al norte y +π/2 al sur. El modelo se incluye con z=0.01 m, como en el escenario de cruce existente. La altura de paredes y la pose deben comprobarse en Gazebo.

Separación de responsabilidades: el generador define la topología; el integrador construye la geometría; Gazebo proporciona sensores; DFS explora sin mapa previo. El JSON de referencia es exclusivo del evaluador experimental.
