"""Undistort + write a COLMAP-format dataset for a scan. init: lidar (dense fused, metric) or sfm (camera-only landmarks)."""
import sys,shutil; from common import *; from concurrent.futures import ThreadPoolExecutor
from scipy.spatial.transform import Rotation as Ro; from scipy.spatial import cKDTree
def refined(s,tag=''):
    z=np.load(f'{ROOT}/work/ba_{s}{tag}.npz'); F=load(s)
    for i,f in enumerate(F): f['c2w']=z['c2w'][i]; f['fx']=f['fy']=z['I'][i,0]; f['K'][0,0]=f['K'][1,1]=f['fx']; f['dist']=np.array([*z['dist'],0,0]); f['obs']=int((z['cam']==i).sum())
    return F,z
def fused(F,vox=.012,st=1):
    """confidence-2 LiDAR points, coloured, rejected if other views see through them, voxel averaged."""
    DC=[depth(f) for f in F]; P,Cc=[],[]
    for i,f in enumerate(F):
        d,c=DC[i]; k=d.shape[1]/f['width']; v,u=np.mgrid[0:144:st,0:256:st]; px=np.stack([(u.ravel()+.5)/k,(v.ravel()+.5)/k],1)
        X=lift(f,px,(d,c),.05); ok=np.isfinite(X[:,0]); n=cv2.undistortPoints(px[ok][:,None],f['K'],f['dist'])[:,0]; z=X[ok,2]
        W=np.c_[n*z[:,None],z]@f['c2w'][:3,:3].T+f['c2w'][:3,3]
        im=cv2.imread(f"{ROOT}/data/{f['scan']}/{f['image']}",cv2.IMREAD_REDUCED_COLOR_8)[:,:,::-1]; h,w=im.shape[:2]
        col=im[np.clip((px[ok,1]*h/f['height']).astype(int),0,h-1),np.clip((px[ok,0]*w/f['width']).astype(int),0,w-1)]
        see=np.zeros(len(W),int); agree=np.zeros(len(W),int)
        for j,g in enumerate(F):
            if i==j: continue
            q=(W-g['c2w'][:3,3])@g['c2w'][:3,:3]; zz=np.maximum(q[:,2],1e-3); a=(q[:,0]/zz*g['fx']+g['cx'])*k; b=(q[:,1]/zz*g['fy']+g['cy'])*k
            m=(q[:,2]>.2)&(a>=1)&(a<255)&(b>=1)&(b<143); a,b=a[m].astype(int),b[m].astype(int); dd,cc=DC[j]; r=dd[b,a]-zz[m]; hi=cc[b,a]==2
            see[m]+=hi&(r>.12); agree[m]+=hi&(abs(r)<.05)
        good=see<=agree; P.append(W[good]); Cc.append(col[good])
    P,Cc=np.concatenate(P),np.concatenate(Cc).astype(float); key=np.floor(P/vox).astype(np.int64); _,inv,n=np.unique(key,axis=0,return_inverse=True,return_counts=True); inv=inv.ravel()
    A=np.zeros((len(n),3));B=np.zeros((len(n),3)); np.add.at(A,inv,P); np.add.at(B,inv,Cc); A/=n[:,None];B/=n[:,None]
    d=cKDTree(A).query(A,k=9)[0][:,8]; ok=d<vox*4; return A[ok],B[ok]
def write_ply(p,X,C):
    v=np.empty(len(X),dtype=[('x','<f4'),('y','<f4'),('z','<f4'),('red','u1'),('green','u1'),('blue','u1')])
    for i,k in enumerate('xyz'): v[k]=X[:,i]
    for i,k in enumerate(['red','green','blue']): v[k]=C[:,i]
    with open(p,'wb') as f: f.write(('ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n'%len(X)).encode()); f.write(v.tobytes())
def build(s,init,W=1920,hold=8):
    F,z=refined(s); hold=0 if init=='full' else hold; out=f'{ROOT}/work/ds_{s}_{init}'; img=f'{ROOT}/work/und_{s}'; os.makedirs(img,exist_ok=True); os.makedirs(f'{out}/sparse/0',exist_ok=True)
    H=W*9//16; k=W/3840; cams=[]
    def und(f):
        o=f"{img}/{f['index']:06d}.jpg"; Kn=np.array([[f['fx']*k,0,W/2],[0,f['fx']*k,H/2],[0,0,1]])
        if not os.path.exists(o):
            im=cv2.imread(f"{ROOT}/data/{s}/{f['image']}"); K2=Kn.copy(); K2[:2]*=2; K2[0,2]=W;K2[1,2]=H
            m=cv2.initUndistortRectifyMap(f['K'],f['dist'],None,K2,(2*W,2*H),cv2.CV_32FC1); im=cv2.resize(cv2.remap(im,*m,cv2.INTER_CUBIC,borderMode=cv2.BORDER_REPLICATE),(W,H),interpolation=cv2.INTER_AREA); cv2.imwrite(o,im,[1,95])
    with ThreadPoolExecutor(4) as ex: list(ex.map(und,F))
    use=[f for f in F if f['obs']>=30]; print(s,init,'frames used',len(use),'dropped (weak pose)',[f['index'] for f in F if f['obs']<30])
    if not os.path.lexists(f'{out}/images'): os.symlink(img,f'{out}/images')
    ci,im=open(f'{out}/sparse/0/cameras.txt','w'),open(f'{out}/sparse/0/images.txt','w')
    if init=='full' and os.path.exists(f'{ROOT}/work/T_map_{s}.npy'):   # final splats live in the shared atlas frame
        Tm=np.load(f'{ROOT}/work/T_map_{s}.npy')
        for f in use: f['c2w']=Tm@f['c2w']
    for f in use:
        i=f['index']+1; w=np.linalg.inv(f['c2w']); q=Ro.from_matrix(w[:3,:3]).as_quat(); ci.write(f"{i} PINHOLE {W} {H} {f['fx']*k} {f['fx']*k} {W/2} {H/2}\n")
        im.write(f"{i} {q[3]} {q[0]} {q[1]} {q[2]} {w[0,3]} {w[1,3]} {w[2,3]} {i} {f['index']:06d}.jpg\n\n")
    ci.close();im.close()
    if init in('lidar','full'): X,C=fused([f for f in use if hold==0 or f['index']%hold!=0])
    else:
        X=z['X']; c=np.bincount(z['pt'],minlength=len(X)); C=np.full((len(X),3),128.); o=np.argsort(z['cam'])
        for i in np.unique(z['cam']):
            g=cv2.imread(f"{ROOT}/data/{s}/{F[i]['image']}",cv2.IMREAD_REDUCED_COLOR_4)[:,:,::-1]; m=z['cam']==i; p=(z['uv'][m]/4).astype(int); C[z['pt'][m]]=g[np.clip(p[:,1],0,g.shape[0]-1),np.clip(p[:,0],0,g.shape[1]-1)]
        X,C=X[c>=2],C[c>=2]
    with open(f'{out}/sparse/0/points3D.txt','w') as fo: fo.writelines(f'{i+1} {x[0]:.5f} {x[1]:.5f} {x[2]:.5f} {int(c[0])} {int(c[1])} {int(c[2])} 0.5 1 0 2 0\n' for i,(x,c) in enumerate(zip(X,C)))
    write_ply(f'{ROOT}/work/{s}_{init}.ply',X,C); print(s,init,'init points',len(X))
if __name__=='__main__': build(sys.argv[1],sys.argv[2])
