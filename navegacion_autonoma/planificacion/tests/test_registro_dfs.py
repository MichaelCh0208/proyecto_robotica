import csv
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from registro_dfs import RegistroDFS


class TestRegistroDFS(unittest.TestCase):
    def setUp(self):
        self.r = RegistroDFS()

    def test_arranque_vacio(self):
        self.assertEqual(self.r.grafo_confirmado(), ({}, []))

    def test_numero_de_eventos(self):
        a = self.r.registrar('cruce_observado', 0)
        b = self.r.registrar('decision_dfs', 1, decision='explorar')
        self.assertEqual((a.numero, b.numero), (1, 2))

    def test_reloj_no_retrocede(self):
        self.r.registrar('cruce_observado', 3)
        with self.assertRaises(ValueError): self.r.registrar('cruce_observado', 2)

    def test_tiempo_invalido(self):
        for x in (-1, float('nan'), float('inf'), True, None):
            with self.subTest(x=x), self.assertRaises(ValueError): self.r.registrar('cruce_observado', x)

    def test_posicion_incompleta(self):
        with self.assertRaises(ValueError): self.r.registrar('cruce_observado', 1, x=2)

    def test_posicion_invalida(self):
        with self.assertRaises(ValueError): self.r.registrar('cruce_observado', 1, x=float('inf'), y=0)

    def test_tipo_invalido(self):
        with self.assertRaises(ValueError): self.r.registrar('llegada_inventada', 1)

    def test_id_maniobra_repetido(self):
        self.r.registrar('maniobra_iniciada', 1, id_maniobra='m1')
        with self.assertRaises(ValueError): self.r.registrar('maniobra_iniciada', 2, id_maniobra='m1')

    def test_parcial_no_dibuja_arista(self):
        self.r.registrar('nodo_nuevo_registrado', 0, nodo='N0')
        self.r.registrar('nodo_nuevo_registrado', 1, nodo='N1')
        self.r.registrar('maniobra_iniciada', 2, id_maniobra='m1')
        self.r.registrar('maniobra_parcial', 3, id_maniobra='m1', detalle='giro_completado')
        self.assertEqual(self.r.grafo_confirmado()[1], [])

    def test_no_dibujar_solo_por_llegada_del_controlador(self):
        self.r.registrar('maniobra_iniciada', 1, id_maniobra='m1')
        self.r.registrar('llegada_confirmada_controlador', 2, id_maniobra='m1')
        self.assertEqual(self.r.grafo_confirmado()[1], [])

    def test_no_aceptar_arista_sin_confirmacion(self):
        self.r.registrar('maniobra_iniciada', 1, id_maniobra='m1')
        with self.assertRaises(ValueError):
            self.r.registrar('llegada_registrada_dfs', 2, id_maniobra='m1', origen='N0', destino='N1')

    def test_arista_confirmada(self):
        self.r.registrar('nodo_nuevo_registrado', 0, nodo='N0', x=0, y=0)
        self.r.registrar('nodo_nuevo_registrado', 0, nodo='N1', x=1, y=0)
        self.r.registrar('maniobra_iniciada', 1, id_maniobra='m1')
        self.r.registrar('llegada_confirmada_controlador', 2, id_maniobra='m1')
        self.r.registrar('llegada_registrada_dfs', 3, id_maniobra='m1', origen='N0', destino='N1')
        self.assertEqual(self.r.grafo_confirmado()[1], [('N0', 'N1', 'm1')])

    def test_no_dibujar_nodo_no_registrado(self):
        self.r.registrar('nodo_nuevo_registrado', 0, nodo='N0')
        self.r.registrar('maniobra_iniciada', 1, id_maniobra='m1')
        self.r.registrar('llegada_confirmada_controlador', 2, id_maniobra='m1')
        self.r.registrar('llegada_registrada_dfs', 3, id_maniobra='m1', origen='N0', destino='N1')
        self.assertEqual(self.r.grafo_confirmado()[1], [])

    def test_bloqueo_no_dibuja_arista(self):
        self.r.registrar('maniobra_iniciada', 1, id_maniobra='m1')
        self.r.registrar('maniobra_bloqueada', 2, id_maniobra='m1', detalle='giro_fallido')
        with self.assertRaises(ValueError):
            self.r.registrar('llegada_confirmada_controlador', 3, id_maniobra='m1')

    def test_no_confirmacion_duplicada(self):
        self.r.registrar('maniobra_iniciada', 1, id_maniobra='m1')
        self.r.registrar('llegada_confirmada_controlador', 2, id_maniobra='m1')
        with self.assertRaises(ValueError):
            self.r.registrar('llegada_confirmada_controlador', 3, id_maniobra='m1')

    def test_nodo_duplicado(self):
        self.r.registrar('nodo_nuevo_registrado', 0, nodo='N0')
        with self.assertRaises(ValueError): self.r.registrar('nodo_nuevo_registrado', 1, nodo='N0')

    def test_guardar_jsonl_csv(self):
        self.r.registrar('cruce_observado', 1, nodo='N0', detalle='prueba')
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            self.r.guardar_jsonl(path/'eventos.jsonl')
            self.r.guardar_csv(path/'eventos.csv')
            data = [json.loads(s) for s in (path/'eventos.jsonl').read_text().splitlines()]
            self.assertEqual(data[0]['tipo'], 'cruce_observado')
            with (path/'eventos.csv').open(newline='') as f:
                self.assertEqual(list(csv.DictReader(f))[0]['tipo'], 'cruce_observado')

    def test_svg_escapa_etiquetas(self):
        self.r.registrar('nodo_nuevo_registrado', 0, nodo='<N1>')
        with tempfile.TemporaryDirectory() as tmp:
            p = self.r.guardar_svg(Path(tmp)/'grafo.svg')
            s = p.read_text()
            self.assertIn('&lt;N1&gt;', s)
            self.assertNotIn('<N1>', s)

    def test_svg_no_presume_distancias(self):
        self.r.registrar('nodo_nuevo_registrado', 0, nodo='N0', x=0, y=0)
        with tempfile.TemporaryDirectory() as tmp:
            texto = self.r.guardar_svg(Path(tmp)/'grafo.svg').read_text()
            self.assertIn('no representa distancias reales', texto)


if __name__ == '__main__': unittest.main()
