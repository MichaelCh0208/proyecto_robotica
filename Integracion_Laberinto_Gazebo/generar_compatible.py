"""Usa el generador original sin editarlo; reintenta puertos demasiado estrechos."""
import argparse, random, sys
from pathlib import Path
import numpy as np
from geometria_laberinto import validar

def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--filas',type=int,default=5); p.add_argument('--columnas',type=int,default=5); p.add_argument('--semilla',type=int,default=42); p.add_argument('--salida',type=Path,required=True); a=p.parse_args()
    if min(a.filas,a.columnas)<3: p.error('Dimensiones mínimas: 3 x 3')
    if a.salida.suffix!='.npz' or a.salida.exists(): p.error('Usa una ruta NPZ nueva')
    sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'generador_laberinto')); from generar_laberinto import Laberinto
    random.seed(a.semilla)
    for intento in range(1,1001):
        m,(e,s)=Laberinto(a.filas,a.columnas).Crear_Laberinto_Bid()
        try: validar(m,e,s)
        except ValueError: continue
        a.salida.parent.mkdir(parents=True,exist_ok=True); np.savez_compressed(a.salida,matriz=m,entrada=e,salida=s); print(f'{a.salida}: entrada={e}, salida={s}, intento={intento}'); return
    p.error('No se consiguió un laberinto compatible en 1000 intentos')
if __name__=='__main__': main()
