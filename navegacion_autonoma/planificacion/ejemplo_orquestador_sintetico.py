"""DEMO SINTÉTICA: no es una prueba en Gazebo ni representa telemetría real."""
from pathlib import Path
from orquestador_dfs import OrquestadorDFS
from reconocimiento_espacial import Centro
from confirmacion_geometrica import ObservacionCruce


def geom():
    return ObservacionCruce(yaw=0.0, frente=True, izquierda=True, atras=True, derecha=True)


def ejecutar():
    o = OrquestadorDFS(radio_m=0.10)
    o.registrar_raiz('A', ['a_B'], Centro(0,0), geom(), tiempo_s=0)
    ida = o.proponer(tiempo_s=1, limite_s=20)
    print('DECISIÓN DE IDA:', ida.propuesta)
    o.evento_parcial(ida.id_maniobra, 'giro_completado', tiempo_s=2)
    o.confirmar_llegada(ida.id_maniobra, 'B', ['a_A'], 'a_A',
                        Centro(1,0), geom(), tiempo_s=3,
                        controlador_confirma_llegada=True,
                        robot_detenido_confirmado=True)
    regreso = o.proponer(tiempo_s=4, limite_s=20)
    print('DECISIÓN DE REGRESO:', regreso.propuesta)
    o.confirmar_llegada(regreso.id_maniobra, 'A', ['a_B'], 'a_B',
                        Centro(0.02,0), geom(), tiempo_s=6,
                        controlador_confirma_llegada=True,
                        robot_detenido_confirmado=True)
    print('RESULTADO:',o.proponer(tiempo_s=7, limite_s=20).estado)
    carpeta = Path('resultados_dfs_ejemplo')
    for archivo in o.guardar_evidencias(carpeta):
        print('EVIDENCIA SINTÉTICA:',archivo)


if __name__ == '__main__':
    ejecutar()
