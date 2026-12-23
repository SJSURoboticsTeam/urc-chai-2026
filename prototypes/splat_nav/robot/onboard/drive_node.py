#!/usr/bin/env python3
"""Runs ON THE ROBOT. Drives to a goal and back: PRM + live depth obstacles + fused pose. Publishes /cmd_vel only with --live.
Pose fixes come from vps_client.py over a localhost TCP port (SSH tunnel). Stops on: e-stop, any teleop, stale camera, stale fixes,
lost link, obstacle in the corridor, no route, LED not confirmed blue, time limit, Ctrl-C/kill. Motor watchdog stops the wheels 0.5 s after silence."""
import sys,os,json,time,socket,struct,threading,argparse,signal; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np,cv2,rclpy; from rclpy.node import Node; from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import Image,CameraInfo,Imu; from nav_msgs.msg import Odometry; from geometry_msgs.msg import Twist; from std_msgs.msg import Bool,String
from nav import Fusion,wrap; from planner import follow; from brain import Brain; from safety import safe; from lidar_track import Tracker; from sensor_msgs.msg import PointCloud2; from sensor_msgs_py import point_cloud2 as pc2; from collections import deque; from rclpy.qos import QoSProfile,ReliabilityPolicy; from ground_pose import mount
A=argparse.ArgumentParser(); A.add_argument('--live',action='store_true'); A.add_argument('--goal',type=float,nargs=2,default=[-2.72,2.5]); A.add_argument('--face',type=float,nargs=2,default=[-2.95,2.98]); A.add_argument('--vmax',type=float,default=.12); A.add_argument('--limit',type=float,default=240); A.add_argument('--leg',type=float,default=0,help='test: only advance this many metres, no return'); A.add_argument('--home',type=float,nargs=3,help='return here instead of the start pose'); A.add_argument('--need-led',action='store_true'); A.add_argument('--port',type=int,default=5599); a=A.parse_args()
here=os.path.dirname(os.path.abspath(__file__)); cal=np.load(here+'/calib.npz'); stamp=lambda m:m.header.stamp.sec+m.header.stamp.nanosec*1e-9
class Led:
    """ledd UDP protocol (~/led/led/README.md). ok is true only while the strip has recently confirmed blue."""
    HOSTS=[h for h in os.environ.get('LED_HOST','').split(',') if h]
    def __init__(s): s.host=None; s.want=False; s.t_ok=-1e9; s.n=0; s.run=True; s.th=threading.Thread(target=s.loop,daemon=True); s.th.start()
    def cmd(s,line,host):
        k=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); k.settimeout(.25); s.n+=1
        try: k.sendto(f'{s.n} {line}'.encode(),(host,7777)); r=k.recv(4096).decode().split(' ',2); return r[0]==str(s.n) and r[1]=='ok'
        except OSError: return False
        finally: k.close()
    def find(s):
        for h in s.HOSTS:
            if s.cmd('ping',h): s.host=h; return True
        s.host=None; return False
    def loop(s):
        while s.run:
            if s.want and (s.host or s.find()):
                if s.cmd('fill 0 0 255',s.host): s.t_ok=time.monotonic()
                elif time.monotonic()-s.t_ok>1.5: s.host=None
            time.sleep(.4)
    @property
    def ok(s): return time.monotonic()-s.t_ok<2.
    def done(s): s.want=False; s.run=False; s.th.join(1.5); return s.host and s.cmd('off',s.host)
class Drive(Node):
    def __init__(s):
        super().__init__('splat_drive'); s.lock=threading.RLock(); s.f=Fusion((.05,.15,.03)); s.br=BR; s.lt=LT; s.t_scan=0.; s.lfit=0.; s.nlid=0; s.sent=deque([(0.,0.)]*3,maxlen=3); s.body=9.; s.res=None; s.t_res=-1e9; s.tg=None; s.ang=0.; s.win=deque(); s.t_tick=None; s.gap=0.; s.led=Led(); s.K=None; s.im=s.dm=None; s.gz=0.; s.bias=[]; s.to=None; s.estop=False; s.teleop=-1e9; s.t_fix=-1e9; s.t_link=-1e9; s.t_cam=-1e9; s.stat='?'; s.nfix=0; s.state='INIT'; s.home=None; s.path=None; s.t_plan=-1e9; s.why=''; s.v=(0.,0.); s.log=[]; s.t0=time.monotonic(); s.blocked_since=None; s.pause_until=0; s.dwell=None; s.reinit=0; s.moved=0.
        s.pub=s.create_publisher(Twist,'cmd_vel',1) if a.live else None; s.st=s.create_publisher(String,'/splat_nav/state',5); s.vz=s.create_publisher(String,'/splat_nav/viz',2)
        for ty,t,cb in((Image,'/camera/image_raw',s.on_im),(Image,'/camera/depth/image_raw',s.on_d),(CameraInfo,'/camera/camera_info',s.on_K),(Imu,'/imu_raw',s.on_imu),(Odometry,'/odom/wheel',s.on_odom)): s.create_subscription(ty,t,cb,QoSProfile(depth=200,reliability=ReliabilityPolicy.BEST_EFFORT) if ty in(Imu,Odometry) else QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        s.create_subscription(PointCloud2,'/lidar/points_raw',s.on_scan,QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        s.create_subscription(Bool,'/e_stop',s.on_e,10); s.create_subscription(Twist,'/cmd_vel_teleop',s.on_tel,10); s.create_timer(.1,s.tick); threading.Thread(target=s.serve,daemon=True).start(); threading.Thread(target=s.mapper,daemon=True).start()
    def on_K(s,m): s.K=np.array(m.k).reshape(3,3)
    def on_im(s,m): s.im=m
    def on_d(s,m): s.dm=m; s.t_cam=time.monotonic()
    def on_scan(s,m):
        t=stamp(m); p=s.pose_at(t)
        if p is None or s.home is None or t-s.t_scan<.18: return
        s.t_scan=t; a=pc2.read_points(m,('x','y','z'),skip_nans=True); s.lt.send(t,np.stack([a['x'],a['y'],a['z']],1).astype(np.float32),p)
    def on_e(s,m): s.estop=bool(m.data)
    def on_tel(s,m): s.teleop=time.monotonic()
    def on_imu(s,m):
        z=m.angular_velocity.z
        if s.state=='INIT' and len(s.bias)<500: s.bias.append(z); s.b0=float(np.median(s.bias))
        s.gz=z-getattr(s,'b0',0.); t=stamp(m); d=0. if s.tg is None else t-s.tg; s.tg=t
        if 0<d<.5: s.ang+=s.gz*d            # every gyro sample is integrated on its own timestamp
    def on_odom(s,m):
        t=stamp(m); d=0 if s.to is None else t-s.to; s.to=t; tw=m.twist.twist
        if 0<d<.6:      # translation from commanded wheel speed (no encoders), rotation from the gyro
            still=abs(tw.linear.x)+abs(tw.linear.y)+abs(tw.angular.z)<1e-3; g=s.ang; s.ang=0.; g=0. if still and abs(s.gz)<.03 else g; s.win.append((t,tw.angular.z*d,g)); s.moved+=abs(tw.linear.x)*d
            with s.lock: s.f.odom(t,np.array([tw.linear.x*d,tw.linear.y*d,g]))
    def pose_at(s,t):
        with s.lock:
            if s.f.x is None: return None
            h=[e for e in s.f.h if e[0]<=t+.02]; return (h[-1][1] if h else s.f.x).copy()
    def depth(s,m): z=np.frombuffer(m.data,np.uint16).reshape(m.height,m.width).astype(np.float32)/1000; return np.where(z>0,1/np.maximum(1/np.maximum(z,1e-3)-float(cal['disp']),.1),0)
    def mapper(s):
        last=None
        while True:
            m=s.dm
            if m is None or m is last or s.K is None: time.sleep(.01); continue
            last=m; t=stamp(m); e=time.monotonic()+.15
            while (s.to is None or s.to<t) and time.monotonic()<e: time.sleep(.005)      # wait until odometry covers the image time
            p=s.pose_at(t)
            if p is not None: s.br.send(dict(t=time.monotonic(),pose=p,now=s.f.x.copy(),d=s.depth(m),K=s.K,goal=s.want_goal(),turning=abs(s.gz)>.2 or s.to<t))
    def want_goal(s): return None if s.home is None or s.state not in('OUT','BACK') else tuple(float(v) for v in(s.goal if s.state=='OUT' else s.home[:2]))
    def slip(s):
        """commanded minus measured turn over the last 2 s (commands act ~0.3 s late)"""
        while s.win and s.win[0][0]<s.win[-1][0]-2.3: s.win.popleft()
        if not s.win: return 0.
        e=s.win[-1][0]; return sum(c for t,c,_ in s.win if t<e-.3)-sum(g for t,_,g in s.win if t>e-2.)
    def serve(s):
        L=socket.socket(); L.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1); L.bind(('127.0.0.1',a.port)); L.listen(1)
        def rx(c,n):
            b=b''
            while len(b)<n:
                r=c.recv(n-len(b)); 
                if not r: raise OSError('closed')
                b+=r
            return b
        while True:
            c,_=L.accept(); c.settimeout(6)
            try:
                while True:
                    rx(c,1); d=s.dm; i=s.im
                    while d is None or i is None or s.K is None or abs(stamp(d)-stamp(i))>.02: time.sleep(.01); d=s.dm; i=s.im
                    t=stamp(i); p=s.pose_at(t); j=cv2.imencode('.jpg',cv2.cvtColor(np.frombuffer(i.data,np.uint8).reshape(i.height,i.width,3),cv2.COLOR_RGB2BGR),[1,95])[1].tobytes(); z=cv2.imencode('.png',np.frombuffer(d.data,np.uint16).reshape(d.height,d.width),[16,1])[1].tobytes()
                    h=json.dumps(dict(t=t,K=s.K.ravel().tolist(),prior=None if p is None else p.tolist(),nj=len(j),nz=len(z))).encode(); c.sendall(struct.pack('>I',len(h))+h+j+z); r=json.loads(rx(c,struct.unpack('>I',rx(c,4))[0])); s.t_link=time.monotonic(); s.stat=r['status']
                    if r['pose'] is not None:
                        with s.lock:
                            was=s.f.x is not None; n=len(s.f.rej); ok=s.f.update(r['t'],np.array(r['pose']),r['sig'],True); 
                            if ok: s.nfix+=1; s.t_fix=time.monotonic()
                            if ok and was and n>=2: s.reinit+=1; s.pause_until=time.monotonic()+1.5; s.path=None
                            s.stat+=' accepted' if ok else ' gated'
            except (OSError,ValueError) as e: s.stat=f'link: {e}'; c.close()
    def halt(s,why): s.v=(0.,0.); s.why=why
    def tick(s):
        n=time.monotonic(); s.gap=max(s.gap*.98,0 if s.t_tick is None else n-s.t_tick); s.t_tick=n; r=s.br.latest()
        if r is not None: s.res=r; s.t_res=r['t']
        for t,p,fit in s.lt.poll():
            s.lfit=fit
            if p is not None and fit>.5:       # wrong places never scored above .16 in tests
                with s.lock:
                    if s.f.update(t,p,[.05,.05,.02]): s.nlid+=1; s.t_fix=time.monotonic()
        try: s.step()
        except Exception as e: s.halt(f'ERROR {e!r}'); s.state='ABORT'
        if s.pub is not None and s.state!='FINISHED':
            m=Twist(); m.linear.x,m.angular.z=map(float,s.v); s.pub.publish(m)
        s.sent.append(tuple(s.v))
        x=s.f.x; q=dict(body_cm=round(100*s.body,1),ros=s.get_clock().now().nanoseconds*1e-9,T=round(time.monotonic()-s.t0,1),state=s.state,why=s.why,cmd=[round(float(k),3) for k in s.v],pose=None if x is None else [round(float(k),3) for k in x],sig_cm=None if x is None else round(float(np.sqrt(max(s.f.P[0,0],s.f.P[1,1]))*100),1),vps=s.stat,nfix=s.nfix,reinit=s.reinit,left=None if s.path is None else round(float(np.hypot(*np.diff(s.path,axis=0).T).sum()),2),new_obst=0 if s.res is None else len(s.res['obst']),switch=0 if s.res is None else s.res['switch'],lfit=round(s.lfit,2),nlid=s.nlid,gap=round(s.gap,2),slip=round(s.slip(),2),led=s.led.ok); s.log.append(q); s.st.publish(String(data=json.dumps(q)))
        if len(s.log)%5==0:
            o=[] if s.res is None else s.res['obst'].tolist(); s.vz.publish(String(data=json.dumps(dict(path=[] if s.path is None else s.path[::3].round(3).tolist(),obst=o,goal=a.goal,face=a.face,home=None if s.home is None else s.home.tolist()))))
        if len(s.log)%10==1: print(json.dumps(q),flush=True)
    def step(s):
        n=time.monotonic(); s.why=''
        if s.state in('FINISHED','ABORT'): return s.halt(s.state if not s.why else s.why)
        if n-s.t0>a.limit: s.state='ABORT'; return s.halt('time limit')
        if n-s.teleop<1.: s.state='ABORT'; return s.halt('a person took over')
        if s.state=='INIT':
            if s.f.x is None or s.nfix<5: return s.halt('waiting for fixes')
            s.home=s.f.x.copy() if a.home is None else np.array(a.home); s.goal=np.array(a.goal); s.led.want=True; s.state='OUT'; s.m0=s.moved; print('HOME',s.home.round(3).tolist(),flush=True)
        for bad,why in((s.estop,'e-stop'),(n-s.t_cam>.5,'camera stale'),(n-s.t_link>5.,'link lost'),(n-s.t_fix>15.,'no trusted fix'),(np.sqrt(max(s.f.P[0,0],s.f.P[1,1]))>.25,'pose lost'),(n-s.t_res>.8,'planner stale'),(a.live and a.need_led and not s.led.ok,'LED not confirmed blue'),(n<s.pause_until,'settling after re-localization')):
            if bad: return s.halt(why)
        if abs(s.slip())>.45: s.state='ABORT'; return s.halt('gyro disagrees with commanded turn')
        x=s.f.x.copy(); weak=n-s.t_fix>5. or np.sqrt(max(s.f.P[0,0],s.f.P[1,1]))>.12      # may still turn on the spot, not advance
        if a.leg and s.state=='OUT' and s.moved-s.m0>=a.leg: s.state='FINISHED'; return s.halt('leg done')
        if s.state in('OUT','BACK'):
            g=s.goal if s.state=='OUT' else s.home[:2]
            if np.hypot(*(x[:2]-g))<.07 or (s.path is not None and np.hypot(*(x[:2]-s.path[-1]))<.05 and np.hypot(*(x[:2]-g))<.3): s.state='FACE' if s.state=='OUT' else 'ALIGN'; s.path=None; s.arr=x.copy(); print('ARRIVED',s.state,x.round(3).tolist(),flush=True); return s.halt('arrived')
            if True:
                s.path=s.res['path']; e=s.res['err'] or 'planning'
                if s.path is not None and np.hypot(*(s.path[-1]-g))>.3: s.path=None      # result for the previous goal
                if s.path is None:
                    s.blocked_since=s.blocked_since or n
                    if n-s.blocked_since>30: s.state='ABORT'
                    return s.halt(str(e))
            v,w,_=follow(x,s.path,a.vmax)
            if v>0 and not s.res['clear']:
                s.blocked_since=s.blocked_since or n
                if n-s.blocked_since>30: s.state='ABORT'
                s.v=(0.,w); s.why='obstacle ahead'; return
            u,s.body,ch=safe(x,(0. if weak else v,w),s.sent,s.res['near'])
            if u==(0.,0.) and (v,w)!=(0.,0.):
                s.blocked_since=s.blocked_since or n
                if n-s.blocked_since>30: s.state='ABORT'
                return s.halt('body would touch an obstacle')
            s.blocked_since=None; s.v=u; s.why='waiting for a position fix' if weak and v>0 else ''; return
        if s.state in('FACE','ALIGN'):
            h=np.arctan2(a.face[1]-x[1],a.face[0]-x[0]) if s.state=='FACE' else s.home[2]; e=wrap(h-x[2])
            if abs(e)>.06:
                u,s.body,_=safe(x,(0.,float(np.clip(1.2*e,-.3,.3)+np.sign(e)*.05)),s.sent,s.res['near']); s.v=u if u[1]*e>0 else (0.,0.); s.why='' if u[1]*e>0 else 'no room to turn'; return
            if s.state=='ALIGN': s.state='FINISHED'; return s.halt('home')
            s.state='DWELL'; s.dwell=n
        if s.state=='DWELL':
            if n-s.dwell>3: s.state='BACK'
            return s.halt('at the weights')
def main():
    global BR,LT; LT=Tracker(here+'/lcal.npz'); BR=Brain(here+'/grid.npz',mount(float(cal['h']),float(cal['pitch']),float(cal['roll']))); rclpy.init(); n=Drive(); go=[True]
    for q in(signal.SIGINT,signal.SIGTERM,signal.SIGHUP): signal.signal(q,lambda *_:go.__setitem__(0,False))
    from rclpy.executors import MultiThreadedExecutor; te=None
    try:
        while go[0] and rclpy.ok():
            rclpy.spin_once(n,timeout_sec=.02)
            if n.state in('FINISHED','ABORT'):
                te=te or time.monotonic()
                if time.monotonic()-te>1.5: break
            if not a.live and time.monotonic()-n.t0>a.limit: break
    finally:
        if n.pub is not None:
            for _ in range(10): n.pub.publish(Twist()); time.sleep(.03)
        n.led.done(); json.dump(dict(log=n.log,path=None if n.path is None else n.path.tolist()),open('/tmp/splat_drive_log.json','w')); n.br.close(); n.lt.close(); print('END',n.state,n.why,json.dumps(n.log[-1]) if n.log else '',flush=True); os._exit(0)
if __name__=='__main__': main()
