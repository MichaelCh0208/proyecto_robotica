"""Geometría métrica de la matriz binaria del generador."""
from dataclasses import dataclass
import math
import numpy as np

@dataclass(frozen=True)
class Geometria:
    ancho: float = .8
    grosor: float = .2
    altura: float = .4
    def __post_init__(self):
        if not all(math.isfinite(v) and v > 0 for v in (self.ancho,self.grosor,self.altura)):
            raise ValueError('Dimensiones físicas inválidas')
    def bordes(self,n):
        return tuple((i//2)*(self.ancho+self.grosor)+(self.grosor if i%2 else 0.) for i in range(n+1))
    def caja(self,shape,rect):
        i,j,ni,nj=rect
        x=self.bordes(shape[1]); y=self.bordes(shape[0]); H=y[-1]
        return ((x[j]+x[j+nj])/2,H-(y[i]+y[i+ni])/2,self.altura/2,x[j+nj]-x[j],y[i+ni]-y[i],self.altura)
    def centro(self,shape,celda):
        return self.caja(shape,(*celda,1,1))[:2]

def validar(m,entrada,salida):
    m=np.asarray(m)
    if m.ndim!=2 or min(m.shape)<3 or any(n%2==0 for n in m.shape) or not np.isin(m,[0,1]).all():
        raise ValueError('Se requiere matriz binaria bidimensional de dimensiones impares >=3')
    R,C=m.shape
    def puerto(p):
        p=np.asarray(p)
        if p.shape!=(2,) or not np.issubdtype(p.dtype,np.integer): raise ValueError('Coordenadas enteras (fila,columna) requeridas')
        i,j=map(int,p)
        if not (0<=i<R and 0<=j<C) or m[i,j]!=0: raise ValueError('Puerto fuera de rango o cerrado')
        if i in (0,R-1) and 0<j<C-1 and j%2: vecino=(1 if i==0 else R-2,j)
        elif j in (0,C-1) and 0<i<R-1 and i%2: vecino=(i,1 if j==0 else C-2)
        else: raise ValueError('Puerto incompatible: debe estar en borde no esquinero y banda impar (0.80 m), no banda de pared (0.20 m)')
        if m[vecino]!=0: raise ValueError('Puerto sin conexión interior')
        return (i,j)
    e,s=puerto(entrada),puerto(salida)
    if e==s: raise ValueError('Entrada y salida coinciden')
    abiertos={(i,j) for i in range(R) for j in range(C) if (i in (0,R-1) or j in (0,C-1)) and m[i,j]==0}
    if abiertos!={e,s}: raise ValueError('Aberturas de borde adicionales')
    if not (m[1::2,1::2]==0).all() or not (m[::2,::2]==1).all(): raise ValueError('La matriz no respeta la retícula lógica del generador')
    vistos={e}; pila=[e]
    while pila:
        i,j=pila.pop()
        for p in ((i-1,j),(i+1,j),(i,j-1),(i,j+1)):
            if 0<=p[0]<R and 0<=p[1]<C and m[p]==0 and p not in vistos: vistos.add(p); pila.append(p)
    if len(vistos)!=int((m==0).sum()): raise ValueError('Espacios transitables desconectados')
    return m,e,s

def pose_entrada(g,shape,p,distancia=.5):
    if not math.isfinite(distancia) or distancia<.2: raise ValueError('Separación exterior mínima: 0.20 m')
    i,j=p; x,y=g.centro(shape,p); H=g.bordes(shape[0])[-1]; W=g.bordes(shape[1])[-1]
    if j==0: return (-distancia,y,.01,0.,0.,0.)
    if j==shape[1]-1: return (W+distancia,y,.01,0.,0.,math.pi)
    if i==0: return (x,H+distancia,.01,0.,0.,-math.pi/2)
    return (x,-distancia,.01,0.,0.,math.pi/2)
