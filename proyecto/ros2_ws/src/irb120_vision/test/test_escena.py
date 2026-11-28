"""La escena representa la mesa y usa el mismo marco que el gemelo."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import yaml

from irb120_vision.escena import capa_camara, cargar_escena, escena_demo, mensajes


class EscenaTest(unittest.TestCase):
    def test_demo_y_marco(self):
        d = cargar_escena(escena_demo())
        self.assertFalse(d['medida'])
        self.assertEqual(d['marco'], 'base_link')
        ids = {o['id'] for o in d['objetos']}
        self.assertTrue({'mesa','cinta_1','cinta_2','cinta_3','cw','cz','cx','p6'} <= ids)

    def test_rechaza_datos_malos(self):
        d = cargar_escena(escena_demo())
        with TemporaryDirectory() as tmp:
            p = Path(tmp) / 'mesa.yaml'
            for campo, valor in [('id','mesa'),('centro_m',[0,0,float('nan')]),('dimensiones_m',[0.,1.,1.])]:
                segundo = {**d['objetos'][1], campo: valor}
                p.write_text(yaml.safe_dump({'escena':{**d,'objetos':[d['objetos'][0],segundo]}}))
                with self.assertRaises(ValueError):
                    cargar_escena(p)

    def test_huella_camara_calibrada(self):
        optica = {'modelo':'opencv_pinhole', 'resolucion_px':[641,481],
                  'matriz_camara':[[640,0,320],[0,640,240],[0,0,1]], 'distorsion':[0,0,0,0,0]}
        d = {'version': 1, 'marco_base': 'base_link', 'marco_camara':'camara_optica',
             'unidad_traslacion':'m', 'intrinsecos':optica,
             'T_base_camara':[[1,0,0,.4],[0,-1,0,.2],[0,0,-1,.7],[0,0,0,1]]}
        with TemporaryDirectory() as tmp:
            p = Path(tmp) / 'camara.yaml'
            p.write_text(yaml.safe_dump(d))
            origen, ejes, huella = capa_camara(p, 200)
        self.assertEqual(origen, [.4,.2,.7])
        self.assertAlmostEqual(ejes[2][1][2], .6)
        self.assertEqual(huella[0], huella[-1])
        self.assertAlmostEqual(huella[0][0], .15)
        self.assertAlmostEqual(huella[0][2], .2)

    def test_markerarray_con_etiquetas_y_camara(self):
        try:
            from builtin_interfaces.msg import Time
            from visualization_msgs.msg import Marker
        except ModuleNotFoundError:
            self.skipTest('Requiere ROS 2 Jazzy')
        d = cargar_escena(escena_demo())
        cam = ([0.,0.,1.], [([0.,0.,1.],[.1,0.,1.])]*3, None)
        marcadores = mensajes(d, Time(), cam).markers
        self.assertEqual(marcadores[0].action, Marker.DELETEALL)
        self.assertTrue(all(m.header.frame_id == 'base_link' for m in marcadores))
        self.assertEqual(sum(m.ns == 'geometria' for m in marcadores), len(d['objetos']))
        self.assertEqual(sum(m.type == Marker.ARROW for m in marcadores), 3)
        self.assertTrue(any('geometría sin medir' in m.text for m in marcadores))
