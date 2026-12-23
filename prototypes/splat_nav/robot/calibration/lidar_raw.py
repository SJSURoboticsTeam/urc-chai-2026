import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
from core import *; from common import *; from lidar_loc import *; from scipy.spatial.transform import Rotation as Ro; from scipy.optimize import least_squares
q=np.load(S+'scan.npz'); P=q['P'].astype(float); r=np.linalg.norm(P,axis=1); P=P[(r>.25)&(r<8)]; g=q['g']/np.linalg.norm(q['g'])
# level with the LiDAR's own IMU, look at height histogram relative to the sensor
R0=Ro.align_vectors([[0,0,1]],[g])[0].as_matrix(); L=P@R0.T; hz=np.hypot(L[:,0],L[:,1]); h,e=np.histogram(L[:,2],np.arange(-3,3,.02)); o=np.argsort(-h)[:10]; print('height peaks (rel. sensor):',sorted([(round(float(e[i]+.01),2),int(h[i])) for i in o]))
def plane(sign,lo,hi):
    k=(L[:,2]*sign>lo)&(L[:,2]*sign<hi)&(hz>.3)&(hz<3); A=L[k]; hh,ee=np.histogram(A[:,2],np.arange(-3,3,.02)); z0=ee[hh.argmax()]+.01; A=A[abs(A[:,2]-z0)<.12]
    for _ in range(12): c=np.linalg.lstsq(np.c_[A[:,0],A[:,1],np.ones(len(A))],A[:,2],rcond=None)[0]; d=A@[-c[0],-c[1],1]-c[2]; A=A[abs(d)<max(.02,2.5*np.median(abs(d)))]
    n=np.array([-c[0],-c[1],1]); s=np.linalg.norm(n); return c[2]/s,n/s,len(A),np.median(abs(d)),A
f=plane(-1,.02,.6); c=plane(1,1.2,2.8); print('floor: sensor height %.3f m, tilt vs gravity %.2f deg, n %d, resid %.1f mm'%(-f[0],np.degrees(np.arccos(f[1][2])),f[2],f[3]*1000)); print('ceiling: %.3f m above sensor, tilt %.2f, n %d, resid %.1f mm -> room height %.3f (map: %.3f)'%(c[0],np.degrees(np.arccos(c[1][2])),c[2],c[3]*1000,c[0]-f[0],0 or 2.37))
for a,b in((.3,.6),(.6,1),(1,1.5),(1.5,2.5)):
    k=(L[:,2]<0)&(L[:,2]>-.6)&(hz>a)&(hz<b); hh,ee=np.histogram(L[k,2],np.arange(-.6,0,.01)); print(' floor ring',a,b,'n',k.sum(),'height peak',round(float(ee[hh.argmax()]+.005),3))
b=np.load(f'{ROOT}/atlas/living_room.npz'); C=b['cloud'].astype(float)@G_M[:3,:3].T-[0,0,float(b['floor_y'])]; hc,ec=np.histogram(C[:,2],np.arange(1.8,2.8,.02)); print('map ceiling height %.2f'%(ec[hc.argmax()]+.01))
M=LidarMap(C); T0=np.linalg.inv(np.eye(4)); t=q['T']; U=np.eye(4); U[:3,:3]=Ro.from_quat(t[3:]).as_matrix(); U[:3,3]=t[:3]; cam=np.array([-1.240,-.701,2.0905]); cs,sn=np.cos(cam[2]),np.sin(cam[2]); B=np.eye(4); B[:2,:2]=[[cs,-sn],[sn,cs]]; B[:2,3]=cam[:2]; np.random.default_rng(0).shuffle(P); Q=voxel(P[:80000],.05); rr=np.linalg.norm(Q,axis=1,keepdims=True); T1=M.icp(Q,B@U)[0]
def fit(bias,scale):
    p=np.zeros(8); fr=[0,1,2,3,4,5]+([6] if bias else [])+([7] if scale else [])
    for th in(.5,.4,.3,.2,.15,.1,.1,.1):
        w=lambda p:(Q*(1+p[7]+p[6]/rr))@Ro.from_rotvec(p[:3]).as_matrix().T@T1[:3,:3].T+T1[:3,3]+p[3:6]; d,j=M.t.query(w(p)); m=(d<th)&M.ok[np.minimum(j,len(M.ok)-1)]
        def F(x): y=p.copy(); y[fr]=x; return ((w(y)[m]-M.P[j[m]])*M.N[j[m]]).sum(1)
        p[fr]=least_squares(F,p[fr],loss='soft_l1',f_scale=.03).x
    d,_=M.t.query(w(p)); pos=T1[:3,3]+p[3:6]; rel=B[:3,:3].T@(pos-B[:3,3]); print('fit bias',bias,'scale',scale,'-> bias %.3f m scale %.4f | within 5cm %.2f | sensor in base'%(p[6],p[7],np.mean(d<.05)),rel.round(3))
for a in((0,0),(1,0),(0,1),(1,1)): fit(*a)
