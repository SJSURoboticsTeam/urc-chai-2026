"""Scan-to-map point-to-plane ICP for the Unitree L2 against the refined metric map. Pure numpy/scipy."""
import numpy as np; from scipy.spatial import cKDTree; from scipy.spatial.transform import Rotation as Ro
def voxel(P,v): _,i=np.unique(np.floor(P/v).astype(np.int64),axis=0,return_index=True); return P[i]
def normals(P,tree,k=16):
    N=np.zeros_like(P); pl=np.zeros(len(P))
    for s in range(0,len(P),50000):
        j=tree.query(P[s:s+50000],k=k,workers=4)[1]; Q=P[j]-P[j].mean(1,keepdims=True); w,V=np.linalg.eigh(np.einsum('nki,nkj->nij',Q,Q)); N[s:s+50000]=V[:,:,0]; pl[s:s+50000]=np.sqrt(w[:,0]/k)
    return N,pl
class LidarMap:
    def __init__(s,P,vox=.03):
        s.P=voxel(P,vox); s.t=cKDTree(s.P); s.N,pl=normals(s.P,s.t); s.ok=pl<.02
    def icp(s,scan,T,iters=(1.,1.,1.,.8,.8,.6,.6,.5,.4,.4,.3,.3,.2,.2,.15,.1,.1,.1),vox=.06):
        """scan: Nx3 in sensor frame, T: initial map<-sensor. Returns T, inlier fraction, rms, information matrix (rot,trans in map axes)."""
        S=voxel(scan,vox); T=T.copy()
        for d in iters:
            W=S@T[:3,:3].T+T[:3,3]; e,j=s.t.query(W,distance_upper_bound=d,workers=4); k=np.isfinite(e); k[k]=s.ok[j[k]]
            if k.sum()<100: return T,0.,np.inf,np.zeros((6,6))
            n=s.N[j[k]]; r=((W[k]-s.P[j[k]])*n).sum(1); w=1/(1+(r/max(.03,d/4))**2); c=T[:3,3]; J=np.c_[np.cross(W[k]-c,n),n]; H=J.T@(J*w[:,None]); x=-np.linalg.solve(H+np.eye(6)*1e-3,J.T@(w*r))
            T[:3,:3]=Ro.from_rotvec(x[:3]).as_matrix()@T[:3,:3]; T[:3,3]=c+x[3:]
        return T,k.mean(),float(np.sqrt((w*r*r).sum()/w.sum())),H/.02**2
def simulate_l2(P,T,n=12000,noise=.02,rng=None):
    """~0.2 s of L2 returns (360 x ~90deg dome) z-buffered from a point cloud. T: map<-sensor, sensor +y up, dome axis = +z (forward mount, as on the robot)."""
    q=(P-T[:3,3])@T[:3,:3]; r=np.linalg.norm(q,axis=1); k=(r>.15)&(r<12); q,r=q[k],r[k]; el=np.degrees(np.arcsin(q[:,2]/r)); az=np.degrees(np.arctan2(q[:,0],q[:,1])); k=el>-3; q,r,el,az=q[k],r[k],el[k],az[k]
    b=((az+180)/1.2).astype(int)*200+((el+3)/1.2).astype(int); o=np.lexsort((r,b)); _,f=np.unique(b[o],return_index=True); i=o[f]; i=i[rng.permutation(len(i))[:n]]; return q[i]*(1+rng.normal(0,noise,len(i))/r[i])[:,None]
if __name__=='__main__':
    import sys,time; from common import *; from plyfile import PlyData; from eval_loc import T_map_query
    rd=lambda s:np.stack([PlyData.read(f'{ROOT}/work/{s}_lidar.ply')['vertex'][k] for k in 'xyz'],1).astype(float)
    sys.argv=[sys.argv[0],DAY,NIGHT]; import eval_loc; eval_loc.Q,eval_loc.M=DAY,NIGHT; T=T_map_query(); D,N=rd(DAY),rd(NIGHT); M=LidarMap(N); rng=np.random.default_rng(0); F=load(DAY); fy=json.load(open(f'{ROOT}/data/{DAY}/metadata.json'))['floorY']; res=[]
    for off,rot in [(.1,5),(.3,10),(.6,20)]:
        E=[]
        for f in F[::4]:
            Tq=np.eye(4); Tq[:3,3]=[f['c2w'][0,3],fy+.2,f['c2w'][2,3]]; Tq[:3,:3]=Ro.from_euler('y',rng.uniform(0,360),degrees=True).as_matrix()
            if cKDTree(D).query(Tq[:3,3])[0]<.15: continue
            S=simulate_l2(D,Tq,rng=rng); g=T@Tq; I=g.copy(); a=rng.uniform(0,2*np.pi); I[:3,3]+=[off*np.cos(a),0,off*np.sin(a)]; I[:3,:3]=Ro.from_euler('y',rng.choice([-1,1])*rot,degrees=True).as_matrix()@I[:3,:3]; t=time.time(); O,fr,rms,_=M.icp(S,I); E.append((np.linalg.norm(O[:3,3]-g[:3,3])*100,np.degrees(np.linalg.norm(Ro.from_matrix(O[:3,:3].T@g[:3,:3]).as_rotvec())),fr,time.time()-t,len(S)))
        E=np.array(E); print(f'init error {off*100:.0f}cm/{rot}deg: n={len(E)} pts {np.median(E[:,4]):.0f} median {np.median(E[:,0]):.1f}cm {np.median(E[:,1]):.2f}deg p90 {np.percentile(E[:,0],90):.1f}cm  converged<10cm {np.mean(E[:,0]<10):.0%}  inlier {np.median(E[:,2]):.2f}  {np.median(E[:,3])*1000:.0f}ms')
