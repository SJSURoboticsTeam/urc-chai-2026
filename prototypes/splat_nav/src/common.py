import json, numpy as np, cv2, os
ROOT=os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DAY,NIGHT,BED='scan_20261220_121716','scan_20261221_224602','scan_20261220_231953'
FLIP=np.diag([1.,-1,-1,1])
def load(s):
    """frames with c2w in OpenCV convention (x right, y down, z fwd), ARKit world (+Y up)."""
    F=[json.loads(l) for l in open(f'{ROOT}/data/{s}/frames.jsonl')]
    for f in F:
        f['scan']=s; f['c2w']=np.array(f['cameraToWorld'],float)@FLIP
        U,_,V=np.linalg.svd(f['c2w'][:3,:3]); f['c2w'][:3,:3]=U@V; f['c2w'][3]=[0,0,0,1]
        f['K']=np.array([[f['fx'],0,f['cx']],[0,f['fy'],f['cy']],[0,0,1.]])
    return F
def depth(f):
    d=cv2.imread(f"{ROOT}/data/{f['scan']}/{f['depth']}",-1)/1000.
    c=cv2.imread(f"{ROOT}/data/{f['scan']}/{f['confidence']}",-1)
    return d,c
def upright_k(c2w):
    """k for np.rot90 that puts gravity closest to image-down."""
    g=c2w[:3,:3].T@np.array([0,-1.,0]); best=0;bv=-9
    for k in range(4):
        # rot90 (ccw) k times: image vector (x,y)->(y,-x)
        x,y=g[0],g[1]
        for _ in range(k): x,y=y,-x
        if y>bv+1e-6: bv=y;best=k
    return best
def rot_pts_back(p,k,w,h):
    """keypoints in rot90^k image -> original wxh image."""
    x,y=p[:,0],p[:,1]
    if k==0: return p.copy()
    if k==1: return np.stack([w-y,x],1)
    if k==2: return np.stack([w-x,h-y],1)
    return np.stack([y,h-x],1)
def lift(f,p,DC=None,maxgrad=.06):
    """full-res pixels -> camera-frame 3D from high-confidence LiDAR; nan where invalid/at depth edges."""
    d,c=DC if DC else depth(f); k=d.shape[1]/f['width']
    u=np.clip((p[:,0]*k).astype(int),1,d.shape[1]-2); v=np.clip((p[:,1]*k).astype(int),1,d.shape[0]-2)
    N=np.stack([d[v+a,u+b] for a in(-1,0,1) for b in(-1,0,1)]); z=N[4]
    ok=(c[v,u]==2)&(z>.15)&(z<4.5)&(np.ptp(N,axis=0)<maxgrad*np.maximum(z,1))
    X=np.stack([(p[:,0]-f['cx'])/f['fx']*z,(p[:,1]-f['cy'])/f['fy']*z,z],1); X[~ok]=np.nan
    return X
