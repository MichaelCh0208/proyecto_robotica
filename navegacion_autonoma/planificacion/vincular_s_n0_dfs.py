#!/usr/bin/env python3
"""Paso 12, sin movimiento: reserva S→N0 y confirma sólo con evidencias reales."""
import argparse
import json
import sys
import time
from pathlib import Path
from enlace_inicio_cruce_dfs import preparar, confirmar


def leer(ruta):
    datos = json.loads(Path(ruta).read_text(encoding='utf-8'))
    if not isinstance(datos, dict):
        raise ValueError(f'JSON inválido: {ruta}')
    return datos


def guardar_nuevo(ruta, contenido):
    ruta = Path(ruta)
    ruta.parent.mkdir(parents=True, exist_ok=True)
    with ruta.open('x', encoding='utf-8') as f:
        json.dump(contenido, f, ensure_ascii=False, indent=2)
        f.write('\n')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    subs=p.add_subparsers(dest='accion', required=True)
    a=subs.add_parser('preparar',help='Guardar propuesta ANTES de mover el robot')
    a.add_argument('--inicio', required=True)
    a.add_argument('--reserva', required=True)
    a.add_argument('--plazo', type=float, default=150.)
    b=subs.add_parser('confirmar',help='Validar llegada y generar grafo S-N0 DESPUÉS del ensayo')
    b.add_argument('--inicio', required=True)
    b.add_argument('--reserva', required=True)
    b.add_argument('--geometria', required=True)
    b.add_argument('--reposo', required=True)
    b.add_argument('--salida', required=True)
    args=p.parse_args()
    try:
        inicio=leer(args.inicio)
        if args.accion=='preparar':
            propuesta=preparar(inicio,instante_reserva_s=time.monotonic(),plazo_maniobra_s=args.plazo)
            guardar_nuevo(args.reserva,propuesta)
            print('RESERVA REGISTRADA:',json.dumps(propuesta,ensure_ascii=False,indent=2))
            print('Use EXACTAMENTE este --id-maniobra en los dos monitores y el controlador:', propuesta['id_maniobra'])
        else:
            reserva=leer(args.reserva)
            geometria=leer(args.geometria)
            reposo=leer(args.reposo)
            o,registro=confirmar(inicio,reserva,geometria,reposo,
                                 instante_confirmacion_s=time.monotonic())
            destino=Path(args.salida)
            destino.mkdir(parents=True,exist_ok=False)
            guardar_nuevo(destino/'conexion_s_n0.json',registro)
            o.guardar_evidencias(destino)
            print('CONEXIÓN S -> N0 CONFIRMADA:',json.dumps(registro,ensure_ascii=False,indent=2))
            print('EVIDENCIAS:',destino)
        return 0
    except (ValueError,RuntimeError,TypeError,KeyError,OSError) as exc:
        print('OPERACIÓN RECHAZADA:',exc,file=sys.stderr)
        return 1

if __name__=='__main__':
    sys.exit(main())
