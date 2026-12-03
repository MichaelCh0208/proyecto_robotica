#!/usr/bin/env python3
"""DFS experimental sin mapa: retícula métrica conocida, ocupación desconocida.
Solo LiDAR/odom; no lee SDF, NPZ ni coordenadas de salida. Para mundos del integrador.
"""
import argparse, json, math, time
from pathlib import Path
from statistics import median
from dfs_topologico import PlanificadorDFS
from seguimiento_pasillo_core import comando_control, normalizar, V_AVANCE, V_PRECAUCION
from estimador_paredes_n0_dfs import estimar_errores_paredes_detalle

DIRS=((1,0),(0,1),(-1,0),(0,-1))
PITCH=1.0; FIRST=1.10; OFFSET=-.035

def sector(scan, angle, width=3):
    vals=[]
    for i,r in enumerate(scan.ranges):
        a=scan.angle_min+i*scan.angle_increment
        if abs(normalizar(a-angle))<=math.radians(width):
            if math.isinf(r) and r>0: vals.append(scan.range_max)
            elif math.isfinite(r) and scan.range_min<=r<=scan.range_max: vals.append(r)
    return median(vals) if len(vals)>=3 else None

def openings(scan, yaw, reference):
    out=[]
    for d in range(4):
        a=normalizar(reference+d*math.pi/2-yaw)
        r=sector(scan,a)
        if r is None or .56<r<.78: return None
        if r>=.78: out.append(str(d))
    return tuple(out)

def exterior(scan, yaw, reference, direction):
    # At one pitch beyond a cell: broad open forward half-plane, not just a cross.
    a=normalizar(reference+direction*math.pi/2-yaw)
    rays=[sector(scan,a+math.radians(k),4) for k in range(-90,91,15)]
    if not all(r is not None and r>1.0 for r in rays): return False
    # Both portal shoulders behind us; a fully empty world is not an exit.
    shoulders=[sector(scan,a+math.radians(k),8) for k in (-135,135)]
    return all(r is not None and .30<r<1.0 for r in shoulders)

def clearance(scan):
    pts=[math.hypot(r*math.cos(scan.angle_min+i*scan.angle_increment)+OFFSET,r*math.sin(scan.angle_min+i*scan.angle_increment)) for i,r in enumerate(scan.ranges) if math.isfinite(r) and scan.range_min<=r<=scan.range_max]
    return min(pts,default=float('inf'))

class Explorer:
    def __init__(self, inverso=False):
        self.inverso=inverso
        self.dfs=PlanificadorDFS(); self.state='INICIO'; self.origin=None; self.ref=0.; self.cell=(0,0); self.dest=(0,0); self.direction=0; self.root=True; self.epoch=0.; self.last_scan=None; self.last_odom=None; self.quiet=0; self.votes=[]; self.edges=set(); self.corr=False; self.reason=''; self.last_pose=None; self.retrocesos=0; self.llegadas=0; self.decision=None
    def event(self,state,now):
        self.state=state; self.epoch=now; self.quiet=0; self.votes=[]; self.last_scan=None; self.last_odom=None; self.corr=False
    def fail(self,msg,now): self.reason=msg; self.event('FALLO',now); return (0.,0.)
    def world(self,cell):
        a=FIRST+cell[0]*PITCH; b=cell[1]*PITCH; c=math.cos(self.ref); s=math.sin(self.ref)
        return self.origin[0]+c*a-s*b,self.origin[1]+s*a+c*b
    def step(self,scan,pose,velocity,scan_id,odom_id,now):
        x,y,yaw=pose; v,w=velocity
        if self.state in ('FALLO','SALIDA','AGOTADO'): return (0.,0.)
        if not all(math.isfinite(k) for k in (*pose,*velocity)): return self.fail('odom_invalida',now)
        if self.state!='INICIO' and now-self.epoch>125: return self.fail('timeout_'+self.state,now)
        if not scan.ranges or not math.isfinite(scan.angle_increment) or scan.angle_increment<=0 or scan.range_max<2.0 or sum(math.isfinite(r) and scan.range_min<=r<=scan.range_max or r==float('inf') for r in scan.ranges)<.90*len(scan.ranges): return self.fail('scan_invalido',now)
        if clearance(scan)<.20: return self.fail('separacion_insegura',now)
        if self.state=='INICIO':
            if odom_id!=self.last_odom:
                self.last_odom=odom_id; self.quiet=self.quiet+1 if abs(v)<.005 and abs(w)<.02 else 0
            if self.quiet>=5:
                front=sector(scan,0); shoulders=[sector(scan,a,8) for a in (-math.pi/4,math.pi/4)]
                if front is None or front<.85 or not all(r is not None and .35<r<1.1 for r in shoulders): return self.fail('entrada_no_compatible_con_pose_inicial',now)
                self.origin=(x,y); self.ref=yaw; self.event('AVANZAR',now)
            return (0.,0.)
        target=self.world(self.dest); heading=self.ref+self.direction*math.pi/2
        dx,dy=target[0]-x,target[1]-y
        along=dx*math.cos(heading)+dy*math.sin(heading); lateral=-dx*math.sin(heading)+dy*math.cos(heading)
        err=normalizar(heading-yaw)
        if self.state=='GIRAR':
            if abs(err)<math.radians(1.5): self.event('REPOSO_GIRO',now); return (0.,0.)
            return (0.,max(-.30,min(.30,1.2*err)))
        if self.state in ('REPOSO_GIRO','CENTRO'):
            if odom_id!=self.last_odom:
                self.last_odom=odom_id; self.quiet=self.quiet+1 if abs(v)<.005 and abs(w)<.02 else 0
            if self.quiet<5: return (0.,0.)
            if self.state=='REPOSO_GIRO': self.event('AVANZAR',now); return (0.,0.)
            if math.hypot(dx,dy)>.045: return self.fail('centro_odom_incompatible',now)
            if scan_id==self.last_scan: return (0.,0.)
            self.last_scan=scan_id
            ex=not self.root and exterior(scan,yaw,self.ref,self.direction)
            exits=openings(scan,yaw,self.ref)
            if exits is not None and self.inverso: exits=tuple(reversed(exits))
            vote=('SALIDA',) if ex else exits
            if vote is None: self.votes=[]; return (0.,0.)
            self.votes=(self.votes+[vote])[-5:]
            if len(self.votes)<5 or any(t!=vote for t in self.votes): return (0.,0.)
            if ex: self.reason='exterior_detectado_por_lidar'; self.event('SALIDA',now); return (0.,0.)
            back=str((self.direction+2)%4)
            if back not in exits: return self.fail('sin_apertura_de_regreso',now)
            node=f'{self.dest[0]},{self.dest[1]}'
            if self.root: exits=tuple(d for d in exits if d!=back)
            else:
                old=f'{self.cell[0]},{self.cell[1]}'
                self.edges.add(tuple(sorted((old,node))))
                if node in self.dfs.nodos and node=='0,0': exits=tuple(d for d in exits if d!='2')
            self.dfs.llegada(node,exits,None if self.root else back)
            self.root=False; self.cell=self.dest; self.llegadas+=1
            decision=self.dfs.decidir(); self.decision=decision.tipo
            if decision.tipo in ('retroceder','retornar_ciclo'): self.retrocesos+=1
            if decision.tipo=='completado': self.reason='dfs_agotado'; self.event('AGOTADO',now); return (0.,0.)
            self.direction=int(decision.salida); dd=DIRS[self.direction]; self.dest=(self.cell[0]+dd[0],self.cell[1]+dd[1]); self.event('GIRAR',now); return (0.,0.)
        if self.state=='AVANZAR':
            if abs(lateral)>.12 or along<-.045 or abs(err)>math.radians(15): return self.fail('deriva_o_sobrepaso',now)
            if along<=.018 and abs(lateral)<.04: self.event('CENTRO',now); return (0.,0.)
            front=sector(scan,0)
            if front is None: return self.fail('frente_no_verificable',now)
            if front<.28: return self.fail('obstaculo_frontal',now)
            speed=V_PRECAUCION if along<.20 or front<.90 else V_AVANCE
            # Reuse bilateral feedback where valid, otherwise bounded odometric heading during openings.
            reading,_=estimar_errores_paredes_detalle(scan)
            correction=max(-.12,min(.12,1.2*normalizar(heading+max(-.12,min(.12,1.5*lateral))-yaw)))
            if reading is not None and along>.20:
                vv,ww,self.corr=comando_control(*reading,self.corr)
                speed=min(speed,vv); correction=max(-.12,min(.12,.5*ww+.5*correction))
            return speed,correction
        return self.fail('estado_desconocido',now)
    def report(self):
        return dict(estado=self.state,motivo=self.reason,celda=self.cell,destino=self.dest,nodos={k:dict(salidas=n.salidas,usadas=sorted(n.usadas),padre=n.padre) for k,n in self.dfs.nodos.items()},aristas=sorted(self.edges),pila=self.dfs.pila,retrocesos=self.retrocesos,llegadas=self.llegadas,decision=self.decision)


def main():
    p=argparse.ArgumentParser(); p.add_argument('--mover',action='store_true'); p.add_argument('--duracion',type=float,default=900); p.add_argument('--orden',choices=('normal','inverso'),default='normal'); p.add_argument('--registro',default='/tmp/exploracion_dfs_mvp.json'); args=p.parse_args()
    if not 0<args.duracion<=1800: p.error('duracion debe estar entre 0 y 1800 s')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import TwistStamped
    class Runner(Node):
        def __init__(self):
            super().__init__('explorador_dfs_mvp'); self.e=Explorer(args.orden=='inverso'); self.scan=None; self.pose=None; self.ts=self.to=0.; self.si=self.oi=None; self.pub=None; self.start=time.monotonic(); self.done=False; self.stop_at=None; self.stop_count=0; self.stop_id=None; self.previous=None
            self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data); self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data); self.create_timer(.05,self.tick)
        def on_scan(self,m):
            stamp=(m.header.stamp.sec,m.header.stamp.nanosec)
            if stamp!=self.si: self.scan=m; self.si=stamp; self.ts=time.monotonic()
        def on_odom(self,m):
            stamp=(m.header.stamp.sec,m.header.stamp.nanosec)
            if stamp==self.oi: return
            q=m.pose.pose.orientation; pt=m.pose.pose.position; self.pose=(pt.x,pt.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))); self.vel=(m.twist.twist.linear.x,m.twist.twist.angular.z); self.oi=stamp; self.to=time.monotonic()
        def send(self,v=0.,w=0.):
            if self.pub is not None:
                m=TwistStamped(); m.header.stamp=self.get_clock().now().to_msg(); m.twist.linear.x=v; m.twist.angular.z=w; self.pub.publish(m)
        def save(self):
            data=self.e.report(); data['parada_confirmada']=self.stop_count>=5; data['pose_odom']=self.pose; Path(args.registro).write_text(json.dumps(data,indent=2),encoding='utf-8')
        def tick(self):
            now=time.monotonic()
            try:
                if self.stop_at is not None:
                    self.send()
                    if self.oi is not None and self.oi!=self.stop_id:
                        self.stop_id=self.oi; self.stop_count=self.stop_count+1 if now-self.to<.7 and abs(self.vel[0])<.005 and abs(self.vel[1])<.02 else 0
                    if self.stop_count>=5 or now-self.stop_at>3: self.save(); self.done=True
                    return
                fresh=self.scan is not None and self.pose is not None and max(now-self.ts,now-self.to)<.7
                if not args.mover:
                    if fresh and self.previous is None:
                        self.previous=True; self.get_logger().info(f'PASIVO: pose={self.pose}, frente={sector(self.scan,0)}, hombros={[sector(self.scan,a,8) for a in (-math.pi/4,math.pi/4)]}, clearance={clearance(self.scan):.3f}, publicadores={self.count_publishers("/cmd_vel")}, suscriptores={self.count_subscribers("/cmd_vel")}')
                    if now-self.start>=min(args.duracion,15):
                        self.e.reason='diagnostico_pasivo_con_sensores' if fresh else 'diagnostico_sin_sensores_recientes'; self.done=True
                    return
                if now-self.start>args.duracion: raise RuntimeError('limite_global')
                if not fresh:
                    if self.pub is not None or now-self.start>10: raise RuntimeError('sensores_no_recientes')
                    return
                if self.pub is None:
                    if self.count_publishers('/cmd_vel')!=0 or self.count_subscribers('/cmd_vel')!=1:
                        if now-self.start<5: return
                        raise RuntimeError('autoridad_o_puente_incompatible')
                    self.pub=self.create_publisher(TwistStamped,'/cmd_vel',10)
                if self.count_publishers('/cmd_vel')!=1 or self.count_subscribers('/cmd_vel')!=1: raise RuntimeError('autoridad_perdida')
                v,w=self.e.step(self.scan,self.pose,self.vel,self.si,self.oi,now); self.send(v,w)
                key=(self.e.state,self.e.cell,self.e.dest)
                if key!=self.previous:
                    self.previous=key; self.get_logger().info(f'{key} nodos={len(self.e.dfs.nodos)} pila={self.e.dfs.pila} decision={self.e.decision} retrocesos={self.e.retrocesos}'); self.save()
                if self.e.state in ('FALLO','SALIDA','AGOTADO'): self.stop_at=now; self.stop_id=self.oi
            except Exception as exc:
                self.e.fail(str(exc),now); self.send(); self.stop_at=now; self.stop_id=self.oi; self.get_logger().error(str(exc))
    rclpy.init(); node=Runner()
    try:
        while rclpy.ok() and not node.done: rclpy.spin_once(node,timeout_sec=.1)
    except KeyboardInterrupt:
        node.e.fail('interrupcion_manual',time.monotonic()); node.send()
    finally:
        node.send(); node.save(); print(json.dumps(dict(node.e.report(),parada_confirmada=node.stop_count>=5),indent=2)); node.destroy_node(); rclpy.try_shutdown()
if __name__=='__main__': main()
