#!/usr/bin/env python3
"""Registra N0 exclusivamente con evidencias fase 4 + reposo validado (pasos 7-9).

CLI offline; no envía velocidades ni automatiza exploración física.
"""
import argparse
import json
from pathlib import Path

from evidencia_raiz_dfs import cargar_json, construir_raiz


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--reposo', required=True, help='JSON reposo_validado paso 8')
    p.add_argument('--geometria', required=True, help='JSON eventos fase 4 paso 9')
    p.add_argument('--salida', required=True, help='Directorio nuevo para registrar la raíz')
    p.add_argument('--id-nodo', default='N0')
    a = p.parse_args()
    carpeta = Path(a.salida)
    if carpeta.exists():
        p.error('El directorio de salida ya existe; no sobrescribir evidencias DFS')
    reposo = cargar_json(a.reposo)
    captura = cargar_json(a.geometria)
    if captura.get('estado_captura') != 'geometria_fase4_confirmada':
        p.error('La captura geométrica no está validada')
    orquestador, resultado = construir_raiz(reposo, captura, id_nodo=a.id_nodo)
    carpeta.mkdir(parents=True, exist_ok=False)
    (carpeta/'raiz_dfs.json').write_text(json.dumps(resultado, ensure_ascii=False, indent=2)+'\n',encoding='utf-8')
    orquestador.registro.guardar_jsonl(carpeta/'eventos.jsonl')
    orquestador.registro.guardar_csv(carpeta/'eventos.csv')
    orquestador.registro.guardar_svg(carpeta/'grafo.svg')
    print('RAÍZ REGISTRADA (sesión odométrica actual):', a.id_nodo)
    print(json.dumps(resultado, ensure_ascii=False, indent=2))
    print('Evidencia guardada en:', carpeta)
    print('No se ha iniciado ninguna decisión ni maniobra DFS.')


if __name__ == '__main__':
    main()
