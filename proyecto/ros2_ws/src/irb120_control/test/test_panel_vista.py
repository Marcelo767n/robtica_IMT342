"""Vista RViz del panel: Displays de visión (caja detectada e imagen de la cámara) y panel lateral. Sin ROS ni RViz."""
from pathlib import Path
import tempfile
import unittest

import yaml

from irb120_control.panel import vista


def config(con_panel):
    with tempfile.TemporaryDirectory() as d:
        carpeta = vista.preparar(Path(d), con_panel=con_panel)
        return yaml.safe_load((carpeta / 'panel.rviz').read_text())


class TestVista(unittest.TestCase):
    def test_displays_de_vision(self):
        displays = {d['Name']: d for d in config(True)['Visualization Manager']['Displays']}
        caja = displays['Visión · caja detectada']
        self.assertEqual(caja['Class'], 'rviz_default_plugins/MarkerArray')
        self.assertEqual((caja['Topic']['Value'], caja['Topic']['Reliability Policy'], caja['Topic']['Durability Policy']),
                         ('/irb120/vision/objeto', 'Reliable', 'Volatile'))
        imagen = displays['Visión · cámara']
        self.assertEqual(imagen['Class'], 'rviz_default_plugins/Image')
        self.assertEqual((imagen['Topic']['Value'], imagen['Topic']['Reliability Policy']), ('/irb120/vision/imagen_anotada', 'Best Effort'))

    def test_no_rompe_lo_anterior(self):
        displays = {d['Name']: d for d in config(True)['Visualization Manager']['Displays']}
        for n in ('Grid', 'ROBOT · postura medida', 'OBJETIVO · naranja', 'Celda CW · escena', 'Estado del panel'):
            self.assertIn(n, displays)
        self.assertEqual(displays['Celda CW · escena']['Topic']['Durability Policy'], 'Transient Local')
        self.assertEqual(len({d['Name'] for d in config(True)['Visualization Manager']['Displays']}),
                         len(config(True)['Visualization Manager']['Displays']))   # nombres únicos

    def test_pinza_del_equipo_en_el_modelo(self):
        import xml.etree.ElementTree as ET
        self.assertTrue(vista.MALLA_PINZA.is_file())
        with tempfile.TemporaryDirectory() as d:
            carpeta = vista.preparar(Path(d))
            for nombre in ('medido', 'objetivo'):
                urdf = yaml.safe_load((carpeta / f'{nombre}.yaml').read_text())['/**']['ros__parameters']['robot_description']
                raiz = ET.fromstring(urdf)
                malla = raiz.find("./link[@name='gripper_link']/visual/geometry/mesh").get('filename')
                self.assertEqual(malla, f'file://{vista.MALLA_PINZA}')
                tcp = raiz.find("./joint[@name='gripper_tcp_joint']/origin").get('xyz')
                self.assertEqual(tcp, '0 0 0.15')   # el TCP del proyecto no cambia

    def test_paneles_y_geometria(self):
        c = config(True)
        self.assertEqual(c['Panels'], [{'Class': vista.PANEL_CLASS, 'Name': 'IRB 120'}])
        self.assertEqual((c['Window Geometry']['Width'], c['Window Geometry']['Height']), (1700, 1000))
        self.assertIn('Visión · cámara', c['Window Geometry'])
        self.assertNotIn('QMainWindow State', c['Window Geometry'])
        sin = config(False)
        self.assertNotEqual(sin.get('Panels'), c['Panels'])
        self.assertIn('Visión · cámara', sin['Window Geometry'])


if __name__ == '__main__':
    unittest.main()
