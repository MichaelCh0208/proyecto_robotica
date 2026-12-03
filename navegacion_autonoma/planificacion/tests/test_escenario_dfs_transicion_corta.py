import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

BASE = Path(__file__).resolve().parents[2]
ORIGINAL = BASE / 'escenarios_prueba' / 'cruce_cuatro_direcciones.sdf'
ESCENARIO = BASE / 'escenarios_prueba' / 'cruce_dfs_transicion_corta.sdf'


def pose(elemento):
    return tuple(float(v) for v in elemento.findtext('pose').split())


class TestEscenarioDFSTransicionCorta(unittest.TestCase):
    def test_copia_conserva_cruce_y_acorta_solo_ramal_frontal(self):
        original = ET.parse(ORIGINAL).getroot()
        corto = ET.parse(ESCENARIO).getroot()
        originales = {m.get('name'): m for m in original.findall('.//model')}
        modelos = {m.get('name'): m for m in corto.findall('.//model')}

        self.assertEqual(set(modelos), set(originales))
        modificados = {'continuacion_izquierda', 'continuacion_derecha',
                       'cierre_frontal_lejano'}
        for nombre in set(modelos) - modificados:
            self.assertEqual(ET.tostring(modelos[nombre]),
                             ET.tostring(originales[nombre]), nombre)

        for nombre, y in (('continuacion_izquierda', .45),
                          ('continuacion_derecha', -.45)):
            model = modelos[nombre]
            self.assertAlmostEqual(pose(model)[0], 3.7)
            self.assertAlmostEqual(pose(model)[1], y)
            self.assertAlmostEqual(float(model.findtext('.//collision/geometry/box/size').split()[0]), 1.4)
            self.assertAlmostEqual(float(model.findtext('.//visual/geometry/box/size').split()[0]), 1.4)

        terminal = modelos['cierre_frontal_lejano']
        self.assertAlmostEqual(pose(terminal)[0] - .05 - 2.6, 1.8)
        self.assertAlmostEqual(float(terminal.findtext('.//collision/geometry/box/size').split()[0]), .1)

        include = corto.find('.//include')
        self.assertEqual(include.findtext('uri'), 'model://turtlebot3_burger')
        self.assertEqual(include.findtext('name'), 'burger')
        robot_pose = tuple(float(v) for v in include.findtext('pose').split())
        self.assertEqual(robot_pose[:2], (2.6, 0.0))
        self.assertEqual(robot_pose[3:], (0.0, 0.0, 0.0))


if __name__ == '__main__':
    unittest.main()
