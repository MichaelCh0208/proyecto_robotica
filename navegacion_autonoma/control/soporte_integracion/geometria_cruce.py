"""Funciones puras de percepción para un cruce +. Sin ROS; comprobables con pruebas.

Ángulos en radianes del LiDAR (0 frente, +pi/2 izquierda, -pi/2 derecha).
No utiliza paredes frontales para estimar el centro.
"""
import math
import statistics

SECTOR_I=(25,85)
SECTOR_D=(275,335)
CAL_I=(80,100)
CAL_D=(260,280)

def rayos(scan,limites):
    for i,r in enumerate(scan.ranges):
        ang=scan.angle_min+i*scan.angle_increment
        deg=math.degrees(ang)%360
        if limites[0]<=deg<=limites[1]:
            yield (deg,float(r))

def rango_valido(scan,r):
    return math.isfinite(r) and scan.range_min<=r<=scan.range_max

def referencia_lateral(scan,lado):
    """Mediana de separaciones perpendiculares, sin usar el ancho nominal."""
    limites=CAL_I if lado=='izquierda' else CAL_D
    ds=[r*abs(math.sin(math.radians(a))) for a,r in rayos(scan,limites)
        if rango_valido(scan,r) and .16 < r*abs(math.sin(math.radians(a))) < .85]
    if len(ds)<8: return None
    med=statistics.median(ds)
    if statistics.median(abs(v-med) for v in ds)>.025: return None
    return med

def borde_proximo(scan,lado,d_pared):
    """Transición sector frontal abierto -> pared lateral compatible.

    No requiere pared frontal ni caras distantes del cruce. Devuelve
    (avance longitudinal desde LiDAR, ángulo de transición, anomalías).
    """
    sector=SECTOR_I if lado=='izquierda' else SECTOR_D
    lect=list(rayos(scan,sector))
    tipos=[]
    for deg,r in lect:
        s=abs(math.sin(math.radians(deg)))
        esperado=d_pared/s
        if esperado>scan.range_max-.10 or esperado<scan.range_min:
            tipos.append('?'); continue
        if math.isinf(r) and r>0 or (rango_valido(scan,r) and r>esperado+.20):
            tipos.append('A')
        elif rango_valido(scan,r) and abs(r-esperado)<=.12:
            tipos.append('P')
        else: tipos.append('?')
    # En la izquierda el extremo frontal corresponde al inicio del sector;
    # en la derecha corresponde al final. Exigimos región abierta consecutiva
    # y transición inmediata a pared compatible.
    seq= list(zip(lect,tipos)) if lado=='izquierda' else list(reversed(list(zip(lect,tipos))))
    # Podemos ignorar pocos rayos ambiguos al comienzo del sector.
    ini=next((i for i,(_,t) in enumerate(seq) if t=='A'),None)
    if ini is None or ini>6: return None
    j=ini
    while j<len(seq) and seq[j][1]=='A': j+=1
    if j-ini<4: return None
    k=next((q for q in range(j,min(j+3,len(seq))) if seq[q][1]=='P'),None)
    if k is None: return None
    ang=(seq[j-1][0][0]+seq[k][0][0])/2
    dx=d_pared/abs(math.tan(math.radians(ang)))
    if not (.08<dx<2.8):return None
    return dx,ang,j-ini

def frontal(scan):
    vals=[r for a,r in rayos(scan,(0,3)) if rango_valido(scan,r)]
    vals +=[r for a,r in rayos(scan,(357,360)) if rango_valido(scan,r)]
    if vals:return statistics.median(vals)
    # infinita = espacio libre más allá del rango, no una pared
    if any(math.isinf(r) and r>0 for a,r in list(rayos(scan,(0,3)))+list(rayos(scan,(357,360)))):
        return math.inf
    return None

def proyectar_borde_en_odom(odom,theta_ref,dx_robot,dy_robot=0.):
    p=odom.pose.pose.position
    q=odom.pose.pose.orientation
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    wx=p.x+math.cos(yaw)*dx_robot-math.sin(yaw)*dy_robot
    wy=p.y+math.sin(yaw)*dx_robot+math.cos(yaw)*dy_robot
    return wx*math.cos(theta_ref)+wy*math.sin(theta_ref)

def yaw_odom(odom):
    q=odom.pose.pose.orientation
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
