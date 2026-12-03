#!/usr/bin/env python3
"""Registra S desde evidencia PASIVA ya validada; no detecta ni mueve al robot."""
import argparse
import json
import math
import sys
from pathlib import Path

from orquestador_laberinto import OrquestadorLaberintoDFS
from reconocimiento_espacial import Centro

def registrar_inicio_desde_evidencia(datos, *, salida):
    if not isinstance(datos,dict) or datos.get('estado')!='inicio_validado':
        raise ValueError('Evidencia inicial no validada')
    sesion=datos.get('sesion_odom')
    if not isinstance(sesion,str) or not sesion.strip():
        raise ValueError('Se requiere sesión odométrica')
    if any(datos.get(c) is not True for c in ('odometria_reciente','scan_reciente','robot_detenido','entrada_habilitada')):
        raise ValueError('Faltan condiciones de inicio verificadas')
    geom=datos.get('geometria_local')
    if not isinstance(geom,dict) or geom.get('frente_sin_obstaculo_proximo') is not True:
        raise ValueError('Falta geometría local compatible')
    p=datos.get('pose_odom')
    if not isinstance(p,dict):
        raise ValueError('Falta pose')
    centro=Centro(float(p['x']),float(p['y']))
    if not all(math.isfinite(float(p[k])) for k in ('yaw','velocidad_lineal','velocidad_angular')):
        raise ValueError('Pose inválida')
    if abs(float(p['velocidad_lineal']))>.015 or abs(float(p['velocidad_angular']))>.05:
        raise ValueError('El robot no está detenido')
    orch=OrquestadorLaberintoDFS(sesion_odom=sesion)
    orch.registrar_inicio(centro, tiempo_s=0., odometria_reciente=True,
                         robot_detenido=True, entrada_habilitada=True)
    salida=Path(salida)
    salida.mkdir(parents=True,exist_ok=True)
    res={'id_nodo':'S','sesion_odom':sesion,'pose_odom':p,'estado':'inicio_registrado',
         'tipo':'raiz_dfs_entrada','salidas_iniciales':['frente'],
         'grafo_conexiones_confirmadas':0,
         'advertencia':'Inicio válido solo para esta sesión odométrica; no se ha recorrido ningún pasillo.'}
    (salida/'inicio_dfs.json').write_text(json.dumps(res,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    orch.guardar_evidencias(salida)
    return res

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--evidencia',required=True)
    ap.add_argument('--salida',required=True)
    args=ap.parse_args()
    try:
        datos=json.loads(Path(args.evidencia).read_text(encoding='utf-8'))
        res=registrar_inicio_desde_evidencia(datos,salida=args.salida)
    except (ValueError,KeyError,TypeError,OSError,RuntimeError) as exc:
        print('REGISTRO RECHAZADO:',str(exc),file=sys.stderr)
        return 1
    print('INICIO S REGISTRADO:',json.dumps(res,ensure_ascii=False,indent=2))
    return 0

if __name__=='__main__':
    sys.exit(main())
