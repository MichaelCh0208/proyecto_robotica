#!/usr/bin/env python3
"""Demostración PURAMENTE SINTÉTICA: S -> N0 -> G, sin mover Gazebo."""
from pathlib import Path
from orquestador_laberinto import OrquestadorLaberintoDFS, EvidenciaObjetivo
from reconocimiento_espacial import Centro
from confirmacion_geometrica import ObservacionCruce


def main():
    o = OrquestadorLaberintoDFS(sesion_odom='demostracion-sintetica')
    o.registrar_inicio(Centro(0,0),tiempo_s=0,odometria_reciente=True,
                      robot_detenido=True,entrada_habilitada=True)
    p1=o.proponer(tiempo_s=1,limite_s=20)
    print('PROPUESTA INICIAL:', p1.propuesta)
    o.confirmar_llegada(p1.id_maniobra,'N0',('frente','izquierda','atras','derecha'),
                        'atras',Centro(2,0), ObservacionCruce(yaw=0,frente=True,
                        izquierda=True,atras=True,derecha=True), tiempo_s=2,
                        controlador_confirma_llegada=True, robot_detenido_confirmado=True)
    p2=o.proponer(tiempo_s=3,limite_s=20)
    print('PROPUESTA DESDE N0:',p2.propuesta)
    evidencia=EvidenciaObjetivo(p2.id_maniobra,'demostracion-sintetica',
                                Centro(3,0),4,'verificacion_sintetica',True)
    r=o.confirmar_salida(evidencia, tiempo_s=4,
                         controlador_confirma_llegada=True,
                         robot_detenido_confirmado=True)
    print('RESULTADO:',r.estado, '|',r.accion)
    paths=o.guardar_evidencias(Path('resultados_dfs_ejemplo')/'inicio_salida_sintetico')
    for path in paths: print('ARCHIVO:', path)
    print('ADVERTENCIA: Confirmaciones simuladas: NO constituyen evidencia de Gazebo.')

if __name__=='__main__':main()
