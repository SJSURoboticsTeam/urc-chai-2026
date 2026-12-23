"""Runs on the Mac: pulls frames from drive_node through the SSH tunnel, localizes, returns ground-constrained poses."""
import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
import os,sys,json,socket,struct,time; from core import *; from localize import *; from ground_pose import *; from scipy.spatial import cKDTree
cal=np.load(CAL+'calib.npz'); Tbc=mount(float(cal['h']),float(cal['pitch']),float(cal['roll'])); b=f'{ROOT}/atlas/living_room.npz'; fy=float(np.load(b)['floor_y']); m=Map.load(b); net=Net(1536); tree=cKDTree(m.cloud.astype(float)@G_M[:3,:3].T-[0,0,fy])
def geo(p,z,K):
    v,u=np.mgrid[4:480:10,4:640:10]; d=z[v,u]; k=(d>.7)&(d<4.5); d,u,v=d[k],u[k],v[k]
    if len(d)<150: return np.nan
    P=np.stack([(u-K[0,2])/K[0,0]*d,(v-K[1,2])/K[1,1]*d,d],1)@Tbc[:3,:3].T+Tbc[:3,3]; c,s=np.cos(p[2]),np.sin(p[2]); W=P@np.array([[c,-s,0],[s,c,0],[0,0,1]]).T+[p[0],p[1],0]; f=P[:,2]>.06; return float(np.mean(tree.query(W[f])[0]<.06+.012*d[f]**2)) if f.sum()>100 else np.nan
def fix(im,raw,K,prior):
    z=raw/1000.; z=np.where(z>0,1/np.maximum(1/np.maximum(z,1e-3)-float(cal['disp']),.1),0).astype(np.float32); q=net.extract(im); uv,X=[],[]; pm=None if prior is None else np.linalg.inv(G_M)@np.array([[np.cos(prior[2]),-np.sin(prior[2]),0,prior[0]],[np.sin(prior[2]),np.cos(prior[2]),0,prior[1]],[0,0,1,fy],[0,0,0,1]])@Tbc
    for j in m.retrieve(q,4 if prior is not None else 8,pm): k=m.kf[j]; a,c=net.match(q,k); o=np.isfinite(k['X'][c,0]); uv.append(q['kp'][a[o]]); X.append(k['X'][c[o]])
    uv,X=np.concatenate(uv),np.concatenate(X); r=pnp(K,uv,X,3.)
    if r is None: return None,f'no pnp ({len(X)})',None
    T=r[0]; h=T[1,3]-fy; Tb=T@np.linalg.inv(Tbc); up=(G_M@Tb)[2,2]
    if abs(h-float(cal['h']))>.25 or up<np.cos(np.radians(12)): return None,'free pose off floor h=%.2f'%h,None
    p,cov,ok,e,lean=solve_lean(uv,X@G_M[:3,:3].T-[0,0,fy],K,Tbc,to_se2(Tb)); g=geo(p,z,K); n=int(ok.sum()); s='n=%d/%d e=%.1f geo=%.2f'%(n,len(uv),e,g)
    zi=np.median(np.linalg.inv(T)[2,:3]@X[ok].T+np.linalg.inv(T)[2,3]) if n else 9.; cm=100*e*zi/K[0,0]; s+=' %.1fcm lean %.1f %.1f'%(cm,*np.degrees(lean))      # near things: a 1 cm map error is many pixels, so judge those in cm
    if np.abs(lean).max()>np.radians(3): return None,'lean '+s,p
    close=n>=150 and n/len(uv)>=.35 and cm<=1.5 and e<=8 and g>.8
    if n<40 or n/len(uv)<.25 or (e>4 and not close) or not(g>.6 or (np.isnan(g) and n>120)): return None,'weak '+s,p
    sg=np.sqrt(np.diag(cov)); return p,s,np.maximum(sg*2,[.04,.04,.02])
if __name__=='__main__':
    c=socket.create_connection(('127.0.0.1',5599),timeout=10); c.settimeout(20); last=None
    def rx(n):
        b=b''
        while len(b)<n:
            r=c.recv(n-len(b))
            if not r: raise SystemExit('robot closed the link')
            b+=r
        return b
    while True:
        t0=time.time(); c.sendall(b'g'); h=json.loads(rx(struct.unpack('>I',rx(4))[0])); im=cv2.imdecode(np.frombuffer(rx(h['nj']),np.uint8),1)[:,:,::-1]; raw=cv2.imdecode(np.frombuffer(rx(h['nz']),np.uint8),-1); t1=time.time(); p,s,sg=fix(im,raw,np.array(h['K']).reshape(3,3),h['prior'])
        cv2.imwrite(LIVE+'live.jpg',im[:,:,::-1]); FD=LIVE+'frames/'; os.makedirs(FD,exist_ok=True); cv2.imwrite(FD+'%.2f.jpg'%h['t'],im[:,:,::-1]); r=json.dumps(dict(t=h['t'],pose=None if p is None else [float(v) for v in p],sig=None if p is None else [float(v) for v in sg],status=s)).encode(); c.sendall(struct.pack('>I',len(r))+r); print(None if p is None else p.round(3),s,'net %.2f loc %.2f'%(t1-t0,time.time()-t1),flush=True)
