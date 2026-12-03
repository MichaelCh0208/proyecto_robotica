#!/usr/bin/env python3
"""Aplica una corrección localizada al cierre frontal de N0.

Se ejecuta una sola vez desde cualquier directorio. Crea una copia de
seguridad antes de escribir y no modifica la lógica de movimiento ni DFS.
"""
from pathlib import Path
import ast
import shutil

BASE = Path(__file__).resolve().parent
CONTROLADOR = BASE / 'seguimiento_pasillo_n0_dfs.py'
RESPALDO = BASE / 'seguimiento_pasillo_n0_dfs.py.bak_cierre_H9'


def reemplazar_una_vez(texto, anterior, nuevo, nombre):
    cantidad = texto.count(anterior)
    if cantidad != 1:
        raise RuntimeError(f'{nombre}: se esperaba exactamente 1 coincidencia; hay {cantidad}. Sin cambios.')
    return texto.replace(anterior, nuevo, 1)


def main():
    original = CONTROLADOR.read_text(encoding='utf-8')
    if 'UMBRAL_PERMANENCIA = ' in original:
        raise RuntimeError('Ya existe UMBRAL_PERMANENCIA. Revisa el archivo; no se aplicaron cambios.')

    actualizado = reemplazar_una_vez(
        original,
        'UMBRAL_PARADA = 0.55',
        'UMBRAL_PARADA = 0.55',
        'Verificación de umbral de parada',
    )
    # Agregar después de la línea completa, respetando sus comentarios.
    lineas = actualizado.splitlines(keepends=True)
    indices = [i for i, linea in enumerate(lineas) if linea.startswith('UMBRAL_PARADA = 0.55')]
    if len(indices) != 1:
        raise RuntimeError('No se encontró exactamente una definición esperada de UMBRAL_PARADA.')
    lineas.insert(indices[0] + 1, 'UMBRAL_PERMANENCIA = 0.58  # histéresis experimental; no cambia parada activa\n')
    actualizado = ''.join(lineas)

    anterior_detener = '''        def detener(self, estado, motivo):
            self.comando()
            self.estado = estado
            self.motivo = motivo
            self.reposo = 0
            self.get_logger().info(f'PARADA: {estado}: {motivo}')'''
    nuevo_detener = '''        def detener(self, estado, motivo):
            self.comando()
            if estado == 'PARADA_CIERRE':
                # Iniciar validación solo con muestras posteriores a la parada.
                self.reposo = 0
                self.racha_cierre = 0
                self.ultima_odom_reposo = self.seq_odom
            self.estado = estado
            self.motivo = motivo
            self.get_logger().info(f'PARADA: {estado}: {motivo}')'''
    actualizado = reemplazar_una_vez(actualizado, anterior_detener, nuevo_detener, 'Método detener')

    actualizado = reemplazar_una_vez(
        actualizado,
        "if lectura is None or lectura[2] > UMBRAL_PARADA:",
        "if lectura is None or lectura[2] > UMBRAL_PERMANENCIA:",
        'Persistencia frontal',
    )
    # Verificar sintaxis antes de reemplazar.
    ast.parse(actualizado, filename=str(CONTROLADOR))
    if RESPALDO.exists():
        raise RuntimeError(f'El respaldo ya existe: {RESPALDO}. Sin cambios; consérvalo o renómbralo.')
    shutil.copy2(CONTROLADOR, RESPALDO)
    CONTROLADOR.write_text(actualizado, encoding='utf-8')
    print(f'Controlador corregido: {CONTROLADOR}')
    print(f'Respaldo original: {RESPALDO}')
    print('No se movió el robot ni se modificó el grafo DFS.')


if __name__ == '__main__':
    main()
