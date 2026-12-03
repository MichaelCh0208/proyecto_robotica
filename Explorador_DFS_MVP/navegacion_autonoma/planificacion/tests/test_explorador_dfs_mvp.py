import sys,math,xml.etree.ElementTree as ET
from pathlib import Path
import unittest
from types import SimpleNamespace
import numpy as np
REPO=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(REPO / "navegacion_autonoma/planificacion"))
from explorador_dfs_mvp import *
root=ET.parse(REPO / "Integracion_Laberinto_Gazebo/mundos/primer_laberinto.sdf"); boxes=[]
for c in root.findall('.//model[@name="laberinto"]//collision'):
 x,y,*_=map(float,c.findtext('pose').split()); a,b,*_=map(float,c.findtext('geometry/box/size').split()); boxes.append((x-a/2,x+a/2,y-b/2,y+b/2))
angles=np.arange(360)*2*math.pi/360

def scan(x,y,yaw):
 x+=OFFSET*math.cos(yaw); y+=OFFSET*math.sin(yaw); dx=np.cos(angles+yaw); dy=np.sin(angles+yaw); rr=np.full(360,np.inf)
 with np.errstate(divide='ignore',invalid='ignore'):
  for l,r,b,t in boxes:
   u=(l-x)/dx; v=(r-x)/dx; q=(b-y)/dy; z=(t-y)/dy
   enter=np.maximum(np.minimum(u,v),np.minimum(q,z)); leave=np.minimum(np.maximum(u,v),np.maximum(q,z)); rr=np.minimum(rr,np.where((leave>=enter)&(enter>0),enter,np.inf))
 rr[rr>3.5]=np.inf
 return SimpleNamespace(ranges=rr.tolist(),angle_min=0,angle_increment=2*math.pi/360,range_min=.12,range_max=3.5)
def run(inverso):
    e=Explorer(inverso); x,y,yaw=-.5,.6,0.; v=w=0.
    for i in range(20000):
        now=i*.1; sc=scan(x,y,yaw); v,w=e.step(sc,(x,y,yaw),(v,w),i,i,now)
        x+=v*.1*math.cos(yaw); y+=v*.1*math.sin(yaw); yaw=normalizar(yaw+w*.1)
        if e.state in ('FALLO','SALIDA','AGOTADO'): break
    return e,x,y,now,v,w

class TestMVP(unittest.TestCase):
    def test_salida_normal(self):
        e,x,y,t,v,w=run(False)
        self.assertEqual(e.state,'SALIDA',e.report()); self.assertGreater(x,3.2); self.assertAlmostEqual(y,2.6,delta=.05); self.assertEqual((v,w),(0.,0.)); self.assertEqual(len(e.dfs.nodos),5)
        print(f'normal: {t:.1f}s, {len(e.dfs.nodos)} nodos, {e.retrocesos} retrocesos')
    def test_salida_con_retroceso(self):
        e,x,y,t,v,w=run(True)
        self.assertEqual(e.state,'SALIDA',e.report()); self.assertGreater(x,3.2); self.assertAlmostEqual(y,2.6,delta=.05); self.assertEqual((v,w),(0.,0.)); self.assertGreaterEqual(e.retrocesos,4)
        print(f'inverso: {t:.1f}s, {len(e.dfs.nodos)} nodos, {e.retrocesos} retrocesos')
    def test_scan_invalido(self):
        e=Explorer(); sc=scan(-.5,.6,0.); sc.ranges=[float('nan')]*360
        self.assertEqual(e.step(sc,(-.5,.6,0.),(0.,0.),1,1,0.),(0.,0.)); self.assertEqual(e.state,'FALLO')
    def test_mundo_vacio_no_es_entrada(self):
        e=Explorer(); sc=scan(-.5,.6,0.); sc.ranges=[float('inf')]*360
        for i in range(6): e.step(sc,(-.5,.6,0.),(0.,0.),i,i,i*.1)
        self.assertEqual(e.state,'FALLO')
if __name__=='__main__': unittest.main()
