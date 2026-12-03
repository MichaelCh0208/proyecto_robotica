import sys, unittest, math
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
from geometria_laberinto import Geometria, validar, pose_entrada
from agrupacion_paredes import agrupar
from convertir_laberinto_sdf import construir

class Pruebas(unittest.TestCase):
    def setUp(self):
        self.m=np.array([[1,1,1,1,1],[0,0,0,0,1],[1,1,1,0,1],[1,0,0,0,0],[1,1,1,1,1]])
        self.e=(1,0); self.s=(3,4); self.g=Geometria()
    def test_dimensiones(self):
        self.assertAlmostEqual(self.g.bordes(7)[-1],3.2)
        self.assertAlmostEqual(self.g.bordes(27)[-1],13.2)
        self.assertAlmostEqual(self.g.centro((7,7),(1,3))[0]-self.g.centro((7,7),(1,1))[0],1)
    def test_validacion(self): validar(self.m,self.e,self.s)
    def test_puerto_estrecho(self):
        m=self.m.copy(); m[2,4]=0; m[3,4]=1
        with self.assertRaisesRegex(ValueError,"Puerto incompatible"): validar(m,self.e,(2,4))
    def test_desconexion(self):
        m=self.m.copy(); m[2,3]=1
        with self.assertRaises(ValueError): validar(m,self.e,self.s)
    def test_agrupacion(self):
        rng=np.random.default_rng(42)
        for m in [self.m,*[rng.integers(0,2,(17,11)) for _ in range(30)]]:
            cuenta=np.zeros_like(m,dtype=int)
            for i,j,h,w in agrupar(m): cuenta[i:i+h,j:j+w]+=1
            np.testing.assert_array_equal(cuenta,m)
            self.assertEqual(agrupar(m),agrupar(m))
    def test_pose(self):
        for p,yaw in [((1,0),0),((0,1),-math.pi/2),((1,4),math.pi),((4,1),math.pi/2)]:
            self.assertAlmostEqual(pose_entrada(self.g,self.m.shape,p)[5],yaw)
    def test_sdf(self):
        root,meta=construir(self.m,self.e,self.s)
        link=root.find("./world/model[@name='laberinto']/link")
        col=link.findall('collision'); vis=link.findall('visual')
        self.assertEqual(len(col),meta['cajas']); self.assertEqual(len(col),len(vis))
        for c,v in zip(col,vis):
            self.assertEqual(c.findtext('pose'),v.findtext('pose')); self.assertEqual(c.findtext('geometry/box/size'),v.findtext('geometry/box/size'))
        self.assertEqual(root.findtext('./world/include/uri'),'model://turtlebot3_burger')
        self.assertLess(meta['cajas'],meta['celdas_pared'])
    def test_area_fisica(self):
        area=sum(self.g.caja(self.m.shape,r)[3]*self.g.caja(self.m.shape,r)[4] for r in agrupar(self.m))
        esperado=sum(self.g.caja(self.m.shape,(i,j,1,1))[3]*self.g.caja(self.m.shape,(i,j,1,1))[4] for i,j in zip(*np.where(self.m==1)))
        self.assertAlmostEqual(area,esperado)
if __name__=='__main__': unittest.main()
