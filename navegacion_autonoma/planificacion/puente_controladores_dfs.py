#!/usr/bin/env python3
"""Puente de VALIDACION, sin actuacion, entre resultados de controladores y DFS.

No inicia procesos ROS, no publica /cmd_vel, no crea reservas ni modifica DFS.
Se usa para auditar una ejecución antes de crear el adaptador activo.
"""
from __future__ import annotations
import argparse
import json
import math
from pathlib import Path
from typing import Any

ESTADOS_TRAMO = {'limite_avance', 'paredes_recuperadas'}
ESTADOS_DETENCION = {'limite_tiempo', 'PARADA_CIERRE', 'cierre_frontal_candidato'}
ESTADOS_ERROR = {'fallo_seguridad', 'interrumpido'}

def cargar(path: str) -> dict[str, Any]:
    data = json.loads(Path(path).read_text(encoding='utf-8'))
    if not isinstance(data, dict):
        raise ValueError('La evidencia debe ser un objeto JSON')
    return data

def pose_valida(v):
    return (isinstance(v, (list,tuple)) and len(v) == 3 and
            all(type(x) in (float,int) and math.isfinite(x) for x in v))

def evaluar(seguimiento: dict, cierre: dict | None = None) -> dict:
    """Solo dictamen; salida de controlador NO equivale a llegada topologica."""
    estado = seguimiento.get('estado')
    inicial, final = seguimiento.get('odometria_inicio'), seguimiento.get('odometria_final')
    sesion = seguimiento.get('sesion_referencial')
    razones = []
    if not isinstance(sesion, str) or not sesion.strip():
        razones.append('sesion ausente')
    if not pose_valida(inicial) or not pose_valida(final):
        razones.append('poses odometricas ausentes/invalidas')
    if seguimiento.get('registra_nodo_dfs') is not False or seguimiento.get('registra_arista_dfs') is not False:
        razones.append('la evidencia pretende registrar DFS')
    if seguimiento.get('movimiento_real') is not True:
        razones.append('no documenta un movimiento activo')
    if estado not in ESTADOS_TRAMO | ESTADOS_DETENCION | ESTADOS_ERROR:
        razones.append('estado de controlador no reconocido')
    # No inferir reposo de la mera finalizacion del proceso.
    requiere_verificacion_reposo = True
    cierre_compatible = False
    if cierre is not None:
        if cierre.get('estado') != 'cierre_geometrico_visible_candidato':
            razones.append('cierre geometrico no candidato')
        if cierre.get('sesion_referencial') != sesion:
            razones.append('sesiones distintas')
        if cierre.get('autoriza_movimiento') is not False or cierre.get('publica_cmd_vel') is not False:
            razones.append('el monitor de cierre no es pasivo')
        p = cierre.get('pose_final_xy')
        if not (pose_valida(final) and isinstance(p, list) and len(p) == 2 and
                all(type(x) in (float,int) and math.isfinite(x) for x in p)):
            razones.append('no es posible comparar posicion final')
        elif math.hypot(final[0]-p[0], final[1]-p[1]) > .01:
            razones.append('posicion de cierre no coincide con el seguimiento')
        cierre_compatible = not razones
    return {
        'sesion': sesion, 'estado_controlador': estado,
        'evidencia_consistente': not razones,
        'motivos_rechazo': razones,
        'tramo_acotado': estado in ESTADOS_TRAMO,
        'requiere_verificacion_reposo': requiere_verificacion_reposo,
        'cierre_geometrico_compatible': cierre_compatible,
        'llegada_dfs_confirmada': False,
        'puede_reservar_retroactivamente': False,
        'habilita_movimiento': False,
        'publica_cmd_vel': False, 'modifica_dfs': False,
    }

def autoprueba():
    h={'sesion_referencial':'prueba','estado':'limite_avance','movimiento_real':True,
       'odometria_inicio':[0.,0.,0.], 'odometria_final':[.2,0.,0.],
       'registra_nodo_dfs':False,'registra_arista_dfs':False}
    r=evaluar(h)
    assert r['evidencia_consistente'] and not r['llegada_dfs_confirmada']
    c={'estado':'cierre_geometrico_visible_candidato','sesion_referencial':'prueba',
       'autoriza_movimiento':False,'publica_cmd_vel':False,'pose_final_xy':[.2,0.]}
    assert evaluar(h,c)['cierre_geometrico_compatible']
    assert not evaluar(h,dict(c,pose_final_xy=[.4,0.]))['evidencia_consistente']
    assert not evaluar(dict(h,registra_arista_dfs=True))['evidencia_consistente']
    return {'autoprueba':'OK', 'publica_cmd_vel':False,'modifica_dfs':False}

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--autoprueba',action='store_true')
    p.add_argument('--seguimiento',type=str)
    p.add_argument('--cierre',type=str)
    args=p.parse_args()
    if args.autoprueba:
        print(json.dumps(autoprueba(),ensure_ascii=False,indent=2));return
    if not args.seguimiento:
        p.error('Se requiere --seguimiento o --autoprueba')
    print(json.dumps(evaluar(cargar(args.seguimiento),cargar(args.cierre) if args.cierre else None),
                     ensure_ascii=False,indent=2))
if __name__=='__main__':
    main()
