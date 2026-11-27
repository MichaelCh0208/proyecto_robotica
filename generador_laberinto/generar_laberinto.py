

class Laberinto:

    def __init__(self, filas, columnas):
        self.filas = filas
        self.columnas = columnas
        self.filasBid=2*filas-3
        self.columnasBid=2*columnas-3
        self.coord_entrada_salida=[None,None]



    def Crear_Matriz(self):
        #Crear una matriz de unos con las dimensiones especificadas
        import numpy as np

        matriz = np.ones((self.filas, self.columnas, 5), dtype=np.uint8)
        #print(matriz)
        return matriz

    def Calcular_Vecinos(self,f,c):

        vecinos=[]
        vecinos.append((f-1, c,0))  # Arriba    #0
        vecinos.append((f+1, c,1))  # Abajo     #1
        vecinos.append((f, c-1,2))  # Izquierda #2
        vecinos.append((f, c+1,3))  # Derecha   #3

        return vecinos

    def Verificar_Vecinos(self,vecinos,matrizlogica):

        vecinos_validos=[]
        for vecino in vecinos:
            f, c,indice = vecino
            if 1 <= f < self.filas-1 and 1 <= c < self.columnas-1 and matrizlogica[f][c][4] == 1:
                vecinos_validos.append(vecino)


        return vecinos_validos

    ##Contruccion de una matriz logica
    def Construir_Laberinto_Logico(self,matrizlogica,filaInicial=1,columnaInicial=1):

        import numpy as np
        import random

        stack=[(filaInicial,columnaInicial)]
        matrizlogica[filaInicial][columnaInicial][4] = 0

        while stack:

            f,c = stack[-1]

            vecinos=self.Calcular_Vecinos(f, c)
            vecinosValidos=self.Verificar_Vecinos(vecinos,matrizlogica)

            if vecinosValidos:
                vecino_elegido = random.choice(vecinosValidos)
                fila,columna,indice = vecino_elegido
                stack.append((fila,columna))

                matrizlogica[vecino_elegido[0]][vecino_elegido[1]][4] = 0  # Marcar como visitado

                if indice == 0:  # Arriba
                    matrizlogica[fila][columna][1] = 0  # Abrir pared inferior del vecino
                    matrizlogica[fila+1][columna][0] = 0  # Abrir pared superior

                elif indice == 1:  # Abajo
                    matrizlogica[fila][columna][0] = 0  # Abrir pared superior del vecino
                    matrizlogica[fila-1][columna][1] = 0  # Abrir pared inferior

                elif indice == 2:  # Izquierda
                    matrizlogica[fila][columna][3] = 0  # Abrir pared derecha del vecino
                    matrizlogica[fila][columna+1][2] = 0  # Abrir pared izquierda

                elif indice == 3:  # Derecha
                    matrizlogica[fila][columna][2] = 0  # Abrir pared izquierda del vecino
                    matrizlogica[fila][columna-1][3] = 0  # Abrir pared derecha

            else:
                stack.pop()

    ##Cosntruccion de la Matriz de Dimensiones nxn
    def Construir_matrizBid(self,matrizlogica):

        import numpy as np

        matrizBid = np.ones((self.filasBid, self.columnasBid), dtype=np.uint8)

        indiceFil=0

        for f in range(1,self.filasBid-1,2):
            indiceCol=0

            for c in range(1,self.columnasBid-1,2):
                #print(f"f: {f}, c: {c}, indiceFil: {indiceFil}, indiceCol: {indiceCol}")
                matrizBid[f][c] = 0  # Marcar la celda como camino
                for i in range(4):

                    if matrizlogica[f-indiceFil][c-indiceCol][i] == 0:
                        if i == 0:  # Arriba
                            matrizBid[f-1][c] = 0
                        elif i == 1:  # Abajo
                            matrizBid[f+1][c] = 0
                        elif i == 2:  # Izquierda
                            matrizBid[f][c-1] = 0
                        elif i == 3:  # Derecha
                            matrizBid[f][c+1] = 0
                indiceCol+=1

            indiceFil+=1


        return matrizBid

    def Vecinos_Entrada_Salida(self,f, c):

        vecinos=[]
        vecinosValidos=[]
        vecinos.append((f-1, c))  # Arriba
        vecinos.append((f+1, c))  # Abajo
        vecinos.append((f, c-1))  # Izquierda
        vecinos.append((f, c+1))  # Derecha

        for vecino in vecinos:
            fil, col = vecino
            if 1 <= fil < self.filasBid-1 and 1 <= col < self.columnasBid-1:
                vecinosValidos.append(vecino)

        return vecinosValidos

    def Abrir_Entrada_Salida(self,matrizBid):

        # Abrir la entrada y salida del laberinto
        import random

        entrada=True
        salida=True

        while entrada or salida:

            filaEntrada=random.randint(1, self.filasBid-2)
            columnaEntrada=random.randint(1, self.columnasBid-2)

            filaSalida=random.randint(1, self.filasBid-2)
            columnaSalid=random.randint(1, self.columnasBid-2)

            celdaEntrada=random.choice([(filaEntrada,0),(0,columnaEntrada)])
            celdaSalida=random.choice([(filaSalida,self.columnasBid-1),(self.filasBid-1,columnaSalid)])

            indiceFilEntrada,indiceColEntrada=celdaEntrada
            indiceFilSalida,indiceColSalida=celdaSalida

            vecinos_entrada=self.Vecinos_Entrada_Salida(indiceFilEntrada,indiceColEntrada)
            vecinos_salida=self.Vecinos_Entrada_Salida(indiceFilSalida,indiceColSalida)

            if entrada:
                for vecino in vecinos_entrada:
                    fila, columna = vecino
                    if matrizBid[fila][columna] == 0 and entrada:
                        matrizBid[indiceFilEntrada][indiceColEntrada] = 0  # Abrir la pared de la entrada
                        self.coord_entrada_salida[0]=(indiceFilEntrada,indiceColEntrada)
                        entrada=False  # Marcar que la entrada ha sido abierta

            if salida:
                for vecino in vecinos_salida:
                    fila, columna = vecino
                    if matrizBid[fila][columna] == 0 and salida:
                        matrizBid[indiceFilSalida][indiceColSalida] = 0  # Abrir la pared de la salida
                        self.coord_entrada_salida[1]=(indiceFilSalida,indiceColSalida)
                        salida=False  # Marcar que la salida ha sido abierta

    def Crear_Laberinto_Bid(self):

        matrizlogica = self.Crear_Matriz()
        self.Construir_Laberinto_Logico(matrizlogica)
        matrizBid=self.Construir_matrizBid(matrizlogica)
        self.Abrir_Entrada_Salida(matrizBid)

        return matrizBid,self.coord_entrada_salida.copy()

    ##Guardamos la matriz Generada y las coordenadas de Entrada y Salida
    def Guardar_Laberinto(self,name, tupla):
        import numpy as np

        matriz,entrada_salida=tupla

        np.savez_compressed(
            f"{name}",
            matriz=matriz,
            entrada=entrada_salida[0],
            salida=entrada_salida[1]
    )

    #Mostrar la Matriz Generada
    def Mostrar_Matriz(self,matriz):

        print("Matriz del Laberinto:")
        print(matriz)

    ##VIzualizacion del laberinto
    def Dibujar_Matriz(self,matriz):

            for i in matriz:
                aux=''
                for j in range(len(i)):
                    if i[j]==1:
                        aux+='█'
                    elif i[j]==0:
                        aux+=' '
                print(aux)


def main():
    """Genera, visualiza y guarda un laberinto en un archivo NPZ nuevo."""
    from pathlib import Path

    # Modifica estas dimensiones si quieres otro tamaño.
    laberinto = Laberinto(15, 15)
    resultado = laberinto.Crear_Laberinto_Bid()
    matriz, coordenadas = resultado


    # Guardar el laberinto en la carpeta "escenarios".
    carpeta = Path(__file__).resolve().parent / "escenarios"
    carpeta.mkdir(parents=True, exist_ok=True)

    archivo = carpeta / "laberinto.npz"

    laberinto.Guardar_Laberinto(archivo, resultado)

    laberinto.Mostrar_Matriz(matriz)
    laberinto.Dibujar_Matriz(matriz)

    print(f"\nArchivo guardado: {archivo}")
    print(f"Entrada: {coordenadas[0]}")
    print(f"Salida: {coordenadas[1]}")



if __name__ == "__main__":
    main()
