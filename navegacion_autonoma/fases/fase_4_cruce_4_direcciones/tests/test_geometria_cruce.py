"""Pruebas sintéticas de geometría (sin ROS/Gazebo)."""
import math
from types import SimpleNamespace
from soporte_integracion.geometria_cruce import referencia_lateral,borde_proximo,frontal

# Segmentos bidimensionales de caras interiores del cruce: x=2.2/3.0 y y=±0.4.
def segmentos(cruce):
    e=[((-.5,.4),(2.2,.4)),((-.5,-.4),(2.2,-.4)),
       ((2.2,.4),(2.2,3.0)),((2.2,-.4),(2.2,-3.0)),
       ((3.,.4),(3.,3.)),((3.,-.4),(3.,-3.)),
       ((2.2,3.),(3.,3.)),((2.2,-3.),(3.,-3.))]
    if cruce:
        e.extend([((3.,.4),(6.2,.4)),((3.,-.4),(6.2,-.4)),((6.2,-.4),(6.2,.4))])
    else:
        e.append(((3.,-3.),(3.,3.)))
    return e

def simular(x,cruce=True):
    rr=[]
    for i in range(360):
        a=math.radians(i);vx,vy=math.cos(a),math.sin(a)
        dist=[]
        for (x1,y1),(x2,y2) in segmentos(cruce):
            if abs(x1-x2)<1e-6:
                if abs(vx)>1e-8:
                    t=(x1-x)/vx;y=vy*t
                    if t>0 and min(y1,y2)-1e-6<=y<=max(y1,y2)+1e-6:dist.append(t)
            elif abs(vy)>1e-8:
                t=y1/vy;xx=x+vx*t
                if t>0 and min(x1,x2)-1e-6<=xx<=max(x1,x2)+1e-6:dist.append(t)
        rr.append(min(dist) if dist else math.inf)
    return SimpleNamespace(ranges=rr,angle_min=0.,angle_increment=math.pi/180,range_min=.12,range_max=12.)

for x in (1.45,1.55,1.65,1.75):
    s=simular(x)
    i=referencia_lateral(s,'izquierda');d=referencia_lateral(s,'derecha')
    bi=borde_proximo(s,'izquierda',i) if i else None
    bd=borde_proximo(s,'derecha',d) if d else None
    print('CRUCE',x,'ancho',i+d if i and d else None,'bordes',bi,bd,'frente',frontal(s))
    if x>=1.55:
        assert bi and bd,(x,bi,bd)
        assert abs((x+bi[0])-2.2)<.065,(x,bi)
        assert abs(bi[0]-bd[0])<.05
    assert abs(i+d-.8)<.025
for x in (1.55,1.65):
    s=simular(x,False)
    i=referencia_lateral(s,'izquierda');d=referencia_lateral(s,'derecha')
    bi=borde_proximo(s,'izquierda',i);bd=borde_proximo(s,'derecha',d)
    print('T',x,'frente',frontal(s),'bordes',bi,bd)
    if bi and bd:assert frontal(s) < (bi[0]+.4+1.0)
print('Pruebas sintéticas: OK')
