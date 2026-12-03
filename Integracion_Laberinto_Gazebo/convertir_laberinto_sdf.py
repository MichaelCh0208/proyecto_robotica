"""Convierte NPZ del generador en mundo SDF 1.9 para Gazebo Harmonic."""
import argparse, json, re
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from geometria_laberinto import Geometria, validar, pose_entrada
from agrupacion_paredes import agrupar

def nodo(parent,tag,text=None,**attrs):
    el=ET.SubElement(parent,tag,attrs)
    if text is not None: el.text=str(text)
    return el

def vector(vals): return ' '.join(f'{v:.9g}' for v in vals)

def caja(link,nombre,pose,size,color):
    for tipo in ('collision','visual'):
        e=nodo(link,tipo,name=nombre+'_'+tipo); nodo(e,'pose',vector(pose)); nodo(nodo(nodo(e,'geometry'),'box'),'size',vector(size))
        if tipo=='visual':
            mat=nodo(e,'material'); nodo(mat,'ambient',color); nodo(mat,'diffuse',color)

def construir(m,entrada,salida,g=Geometria(),nombre='laberinto',distancia=.5):
    m,e,s=validar(m,entrada,salida)
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*',nombre): raise ValueError('Nombre de mundo inválido')
    if g.ancho<.8: raise ValueError('Ancho inferior a 0.80 m no validado para el proyecto')
    root=ET.Element('sdf',version='1.9'); world=nodo(root,'world',name=nombre)
    ph=nodo(world,'physics',name='default_physics',type='ode'); nodo(ph,'max_step_size','0.001'); nodo(ph,'real_time_factor','1')
    for lib,clase in [('physics','Physics'),('user-commands','UserCommands'),('scene-broadcaster','SceneBroadcaster'),('sensors','Sensors')]:
        p=nodo(world,'plugin',filename=f'gz-sim-{lib}-system',name=f'gz::sim::systems::{clase}')
        if lib=='sensors': nodo(p,'render_engine','ogre2')
    luz=nodo(world,'light',name='sun',type='directional'); nodo(luz,'pose','0 0 10 0 0 0'); nodo(luz,'diffuse','0.8 0.8 0.8 1'); nodo(luz,'direction','-0.5 0.3 -1')
    W=g.bordes(m.shape[1])[-1]; H=g.bordes(m.shape[0])[-1]; margen=distancia+1
    suelo=nodo(world,'model',name='suelo'); nodo(suelo,'static','true'); caja(nodo(suelo,'link',name='link'),'suelo',(W/2,H/2,-.05,0,0,0),(W+2*margen,H+2*margen,.1),'0.7 0.7 0.7 1')
    modelo=nodo(world,'model',name='laberinto'); nodo(modelo,'static','true'); link=nodo(modelo,'link',name='estructura'); rects=agrupar(m)
    for k,r in enumerate(rects):
        x,y,z,lx,ly,h=g.caja(m.shape,r); caja(link,f'pared_{k:04d}',(x,y,z,0,0,0),(lx,ly,h),'0.35 0.4 0.52 1')
    pose=pose_entrada(g,m.shape,e,distancia); inc=nodo(world,'include'); nodo(inc,'uri','model://turtlebot3_burger'); nodo(inc,'name','burger'); nodo(inc,'pose',vector(pose))
    meta=dict(matriz_shape=list(m.shape),entrada=list(e),salida=list(s),entrada_xy=g.centro(m.shape,e),salida_xy=g.centro(m.shape,s),pose_robot=pose,ancho_m=W,alto_m=H,celdas_pared=int(m.sum()),cajas=len(rects),geometria=dict(ancho_pasillo=g.ancho,grosor_pared=g.grosor,altura_pared=g.altura))
    ET.indent(root); return root,meta

def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--entrada',type=Path,required=True); p.add_argument('--mundo',type=Path,required=True); p.add_argument('--config',type=Path,default=Path(__file__).with_name('configuracion.json')); p.add_argument('--nombre',default='laberinto'); p.add_argument('--sobrescribir',action='store_true'); a=p.parse_args()
    try:
        cfg=json.loads(a.config.read_text()); g=Geometria(cfg['ancho_pasillo'],cfg['grosor_pared'],cfg['altura_pared']); meta_path=a.mundo.with_suffix('.json')
        if a.mundo.suffix!='.sdf': raise ValueError('La salida debe terminar en .sdf')
        if not a.sobrescribir and (a.mundo.exists() or meta_path.exists()): raise ValueError('Salida existente; usa otro nombre o --sobrescribir')
        with np.load(a.entrada,allow_pickle=False) as d: root,meta=construir(d['matriz'],d['entrada'],d['salida'],g,a.nombre,cfg['distancia_exterior'])
        a.mundo.parent.mkdir(parents=True,exist_ok=True); ET.ElementTree(root).write(a.mundo,encoding='utf-8',xml_declaration=True); meta_path.write_text(json.dumps(meta,indent=2)+'\n'); print(json.dumps(meta,indent=2))
    except (ValueError,OSError,KeyError,TypeError) as exc: p.exit(2,f'Error: {exc}\n')
if __name__=='__main__': main()
