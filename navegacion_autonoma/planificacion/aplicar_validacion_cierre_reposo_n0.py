#!/usr/bin/env python3
"""Paso 14.7. Inserta un modo de solo lectura en el controlador existente.

Aplica un parche de coincidencias exactas, valida sintaxis y hace copia de
seguridad. No abre ROS ni publica comandos.
"""
import ast
from pathlib import Path
import shutil

DIRECTORIO = Path(__file__).resolve().parent
ARCHIVO = DIRECTORIO / 'seguimiento_pasillo_n0_dfs.py'
RESPALDO = DIRECTORIO / 'seguimiento_pasillo_n0_dfs.py.bak_paso14_7'


def sustituir(codigo, viejo, nuevo, etiqueta):
    n = codigo.count(viejo)
    if n != 1:
        raise RuntimeError(f'{etiqueta}: se esperaba una coincidencia exacta; encontradas {n}. No se escribió nada.')
    return codigo.replace(viejo, nuevo, 1)


def transformar(codigo):
    if '--validar-cierre-reposo' in codigo:
        raise RuntimeError('El modo --validar-cierre-reposo ya existe. No se aplica el parche por segunda vez.')
    if 'UMBRAL_PERMANENCIA = 0.58' not in codigo:
        raise RuntimeError('Falta la corrección de histéresis H9; no aplicar este parche.')

    codigo = sustituir(codigo,
        "            self.estado = 'ESPERA_SENSORES'\n",
        "            self.estado = 'ESPERA_SENSORES'\n"
        "            self.validacion_cierre_iniciada = False\n",
        'Estado de inicio')

    ancla = "            if self.estado == 'RECUPERAR_GEOMETRIA':\n                self.procesar_recuperacion(now)\n                return\n"
    nuevo = (
        "            if args.validar_cierre_reposo and not self.validacion_cierre_iniciada:\n"
        "                # No hay publicador en este modo; comprobar antes de entrar al estado real.\n"
        "                if self.pub is not None:\n"
        "                    self.detener('fallo_seguridad', 'Modo reposo con publicador activo')\n"
        "                    self.finalizado = True\n"
        "                    return\n"
        "                tw = self.odom.twist.twist\n"
        "                valores = (tw.linear.x, tw.angular.z)\n"
        "                if not all(math.isfinite(float(z)) for z in valores):\n"
        "                    self.detener('fallo_seguridad', 'Velocidad odometrica no finita')\n"
        "                    self.finalizado = True\n"
        "                    return\n"
        "                if abs(tw.linear.x) > UMBRAL_REPOSO_V or abs(tw.angular.z) > UMBRAL_REPOSO_W:\n"
        "                    self.detener('fallo_seguridad', 'Robot no detenido antes de validar cierre')\n"
        "                    self.finalizado = True\n"
        "                    return\n"
        "                seguro, motivo_bruto = self.seguridad_bruta(self.scan)\n"
        "                if not seguro:\n"
        "                    self.detener('fallo_seguridad', 'Proximidad bruta: ' + str(motivo_bruto))\n"
        "                    self.finalizado = True\n"
        "                    return\n"
        "                self.p0 = self.pose()\n"
        "                self.procesado = self.seq_scan  # no reutilizar el barrido inicial\n"
        "                self.validacion_cierre_iniciada = True\n"
        "                self.detener('PARADA_CIERRE', 'Validacion experimental sin publicador; no autoriza movimiento')\n"
        "                return  # La siguiente iteración necesita un barrido y odometría NUEVOS.\n"
        "            if self.estado == 'RECUPERAR_GEOMETRIA':\n"
        "                self.procesar_recuperacion(now)\n"
        "                return\n"
    )
    codigo = sustituir(codigo, ancla, nuevo, 'Inicialización segura de PARADA_CIERRE')

    ancla = "            if self.estado == 'PARADA_CIERRE':\n                self.comando()\n"
    nuevo = (
        "            if self.estado == 'PARADA_CIERRE':\n"
        "                self.comando()  # No publica nada en modo validación; pub=None.\n"
        "                if args.validar_cierre_reposo:\n"
        "                    tw = self.odom.twist.twist\n"
        "                    if not all(math.isfinite(float(z)) for z in (tw.linear.x, tw.angular.z)):\n"
        "                        self.detener('fallo_seguridad', 'Velocidad odometrica no finita')\n"
        "                        self.finalizado = True\n"
        "                        return\n"
        "                    seguro, motivo_bruto = self.seguridad_bruta(self.scan)\n"
        "                    if not seguro:\n"
        "                        self.detener('fallo_seguridad', 'Proximidad bruta: ' + str(motivo_bruto))\n"
        "                        self.finalizado = True\n"
        "                        return\n"
        "                    if abs(tw.linear.x) > UMBRAL_REPOSO_V or abs(tw.angular.z) > UMBRAL_REPOSO_W:\n"
        "                        # No aceptar rachas de sensores durante desplazamiento.\n"
        "                        self.racha_cierre = 0\n"
        "                        self.reposo = 0\n"
    )
    codigo = sustituir(codigo, ancla, nuevo, 'Guardas de estado PARADA_CIERRE')

    codigo = sustituir(codigo,
        "                 'estado': node.estado, 'motivo': node.motivo, 'movimiento_real': args.mover,\n",
        "                 'estado': node.estado, 'motivo': node.motivo, 'movimiento_real': args.mover,\n"
        "                 'modo_validacion_cierre_reposo': args.validar_cierre_reposo,\n"
        "                 'publica_cmd_vel': node.pub is not None,\n",
        'Evidencia JSON')

    codigo = sustituir(codigo,
        "    g.add_argument('--diagnostico', action='store_true')\n",
        "    g.add_argument('--diagnostico', action='store_true')\n"
        "    g.add_argument('--validar-cierre-reposo', action='store_true',\n"
        "                   help='Ejecuta PARADA_CIERRE sin crear publicador ni mover el robot')\n",
        'Argumento mutuamente excluyente')

    ast.parse(codigo, filename=str(ARCHIVO))
    return codigo


def main():
    original = ARCHIVO.read_text(encoding='utf-8')
    nuevo = transformar(original)
    if RESPALDO.exists():
        raise RuntimeError('Ya existe respaldo de 14.7: ' + str(RESPALDO) + '. Sin cambios.')
    shutil.copy2(ARCHIVO, RESPALDO)
    ARCHIVO.write_text(nuevo, encoding='utf-8')
    print('OK: modo --validar-cierre-reposo instalado en', ARCHIVO)
    print('Respaldo:', RESPALDO)
    print('No se inició ROS, ni se publicó /cmd_vel ni se alteró DFS.')


if __name__ == '__main__':
    main()
