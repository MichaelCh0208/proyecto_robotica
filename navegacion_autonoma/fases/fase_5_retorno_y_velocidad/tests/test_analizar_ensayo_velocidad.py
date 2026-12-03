import sys
import unittest
import os
import importlib.util
import tempfile
from pathlib import Path

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE / 'codigo'))

from analizar_ensayo_velocidad import (
    calcular_metricas, frecuencia_hz, generar_graficas,
)


def rows_synthetic():
    requested = [0.0, .06, .06, .06, .015, .015, .015, 0.0, 0.0, 0.0, 0.0]
    measured =  [0.0, 0.0, .03, .06, .06, .02, .015, .015, .004, .001, 0.0]
    positions = [0.0, 0.0, .02, .08, .16, .21, .25, .30, .38, .52, .55]
    result = []
    for i, (cmd, speed, position) in enumerate(zip(requested, measured, positions)):
        t = i * .1
        result.append({
            'id_prueba': 'synthetic', 'perfil': 'reduccion',
            'reloj_monotonico_s': str(100.0+t),
            'tiempo_monotonico_desde_inicio_s': str(t),
            'tiempo_simulacion_s': str(t), 'stamp_scan_s': str(t),
            'recepcion_scan_monotonica_s': str(100.0+t),
            'stamp_odom_s': str(t), 'recepcion_odom_monotonica_s': str(100.0+t),
            'publicacion_comando_monotonica_s': str(100.0+t),
            'secuencia_scan': str(i+1), 'secuencia_odom': str(i+1),
            'velocidad_solicitada_m_s': str(cmd),
            'velocidad_lineal_medida_m_s': str(speed),
            'velocidad_angular_medida_rad_s': '.001',
            'posicion_longitudinal_m': str(position),
            'posicion_transversal_m': '.002', 'yaw_rad': '.01',
            'desviacion_yaw_desde_inicio_rad': '.01',
            'distancia_frontal_m': '', 'limite_inferior_frontal_m': '3.5',
            'tipo_evidencia_frontal': 'sin_retorno_dentro_del_alcance',
            'estado': 'PARADA_CONFIRMADA' if i == 10 else 'ENSAYO_ACTIVO',
            'motivo': '',
        })
    return result


class TestAnalisisEnsayoVelocidad(unittest.TestCase):
    def test_frecuencias_ignoran_stamps_duplicados(self):
        self.assertAlmostEqual(frecuencia_hz([0, .1, .1, .2, .3]), 10.0)

    def test_metricas_de_respuesta_frenado_y_relojes_separados(self):
        metrics = calcular_metricas(rows_synthetic())
        self.assertAlmostEqual(metrics['frecuencia_lidar_hz'], 10.0)
        self.assertAlmostEqual(metrics['frecuencia_odometria_hz'], 10.0)
        self.assertAlmostEqual(metrics['intervalo_comandos_promedio_s'], .1)
        self.assertAlmostEqual(metrics['desplazamiento_frenado_m'], .25)
        self.assertTrue(metrics['reposo_confirmado'])
        self.assertTrue(metrics['dominios_reloj']['no_se_restan_relojes_distintos'])
        responses = metrics['tiempos_respuesta_observable']
        self.assertEqual(len(responses), 3)
        self.assertAlmostEqual(responses[0]['tiempo_respuesta_observable_s'], .2)
        self.assertAlmostEqual(responses[1]['tiempo_respuesta_observable_s'], .2)
        self.assertAlmostEqual(responses[2]['tiempo_respuesta_observable_s'], .2)
        self.assertAlmostEqual(metrics['tiempo_aceleracion_observable_s'], .2)
        self.assertAlmostEqual(responses[0]['desplazamiento_hasta_respuesta_m'], .08)
        self.assertEqual(len(metrics['tiempos_desaceleracion_observable_s']), 2)
        self.assertIn('no es retardo puro del puente', metrics['interpretacion_respuesta'])

    @unittest.skipUnless(importlib.util.find_spec('matplotlib'),
                         'matplotlib opcional no instalado')
    def test_graficas_se_generan_sin_archivos_en_el_repositorio(self):
        with tempfile.TemporaryDirectory() as tmp:
            os.environ['MPLCONFIGDIR'] = tmp
            target = Path(tmp) / 'ensayo.png'
            generar_graficas(rows_synthetic(), target)
            self.assertTrue(target.is_file())
            self.assertGreater(target.stat().st_size, 0)


if __name__ == '__main__':
    unittest.main()
