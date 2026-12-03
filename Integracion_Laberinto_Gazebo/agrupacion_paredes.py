"""Partición rectangular voraz, determinista y sin solapamientos."""
import numpy as np

def agrupar(matriz):
    m=np.asarray(matriz)
    if m.ndim!=2 or not np.isin(m,[0,1]).all(): raise ValueError('Matriz binaria requerida')
    libre=m.astype(bool).copy(); R,C=libre.shape; rects=[]
    for i in range(R):
        for j in range(C):
            if not libre[i,j]: continue
            ancho=C-j; mejor=(1,1); area=0
            for k in range(i,R):
                w=0
                while w<ancho and libre[k,j+w]: w+=1
                ancho=w
                if not ancho: break
                alto=k-i+1
                if alto*ancho>area: mejor=(alto,ancho); area=alto*ancho
            h,w=mejor; libre[i:i+h,j:j+w]=False; rects.append((i,j,h,w))
    return rects
