"""CPU 3DGS renderer (numba, tile-parallel): RGB, alpha, median depth. ~D435-resolution virtual views, no CUDA needed."""
import numpy as np, numba as nb
from plyfile import PlyData
def load_ply(p,min_op=.02):
    v=PlyData.read(p)['vertex'].data; g=lambda *k:np.stack([v[i] for i in k],1).astype(np.float32)
    X=g('x','y','z'); S=np.exp(g('scale_0','scale_1','scale_2')); q=g('rot_0','rot_1','rot_2','rot_3'); q/=np.linalg.norm(q,axis=1,keepdims=True)
    o=1/(1+np.exp(-v['opacity'].astype(np.float32))); nr=len([n for n in v.dtype.names if n.startswith('f_rest_')]); K=nr//3+1
    sh=np.zeros((len(X),K,3),np.float32); sh[:,0]=g('f_dc_0','f_dc_1','f_dc_2')
    if nr: sh[:,1:]=g(*[f'f_rest_{i}' for i in range(nr)]).reshape(-1,3,K-1).transpose(0,2,1)
    w,x,y,z=q.T; R=np.stack([1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y),2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x),2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)],1).reshape(-1,3,3)
    M=R*S[:,None,:]; cov=np.einsum('nij,nkj->nik',M,M); k=(o>min_op)&np.isfinite(X).all(1)
    return dict(X=X[k],cov=cov[k].astype(np.float32),o=o[k].astype(np.float32),sh=sh[k],S=S[k],R=R[k].astype(np.float32))
def basis(d,K):
    x,y,z=d.T; B=[np.full(len(d),.28209479)]
    if K>1: B+=[-.48860251*y,.48860251*z,-.48860251*x]
    if K>4: B+=[1.09254843*x*y,-1.09254843*y*z,.31539157*(3*z*z-1),-1.09254843*x*z,.54627422*(x*x-y*y)]
    if K>9: B+=[-.59004359*y*(3*x*x-y*y),2.89061144*x*y*z,-.45702705*y*(5*z*z-1),.37317633*z*(5*z*z-3),-.45702705*x*(5*z*z-1),1.44530572*z*(x*x-y*y),-.59004359*x*(x*x-3*y*y)]
    return np.stack(B[:K],1).astype(np.float32)
@nb.njit(parallel=True,fastmath=True,cache=True)
def _splat(uv,inv,bb,z,o,c,W,H,T):
    tw=(W+T-1)//T; th=(H+T-1)//T; cnt=np.zeros(tw*th+1,np.int64)
    for i in range(len(z)):
        for ty in range(bb[i,1]//T,bb[i,3]//T+1):
            for tx in range(bb[i,0]//T,bb[i,2]//T+1): cnt[ty*tw+tx+1]+=1
    st=np.cumsum(cnt); pos=st[:-1].copy(); lst=np.empty(st[-1],np.int32)
    for i in range(len(z)):
        for ty in range(bb[i,1]//T,bb[i,3]//T+1):
            for tx in range(bb[i,0]//T,bb[i,2]//T+1):
                t=ty*tw+tx; lst[pos[t]]=i; pos[t]+=1
    img=np.zeros((H,W,3),np.float32); A=np.zeros((H,W),np.float32); D=np.zeros((H,W),np.float32)
    for t in nb.prange(tw*th):
        x0=(t%tw)*T; y0=(t//tw)*T; x1=min(x0+T,W); y1=min(y0+T,H); left=(x1-x0)*(y1-y0); Tr=np.ones((T,T),np.float32)
        for k in range(st[t],st[t+1]):
            i=lst[k]
            for y in range(max(y0,bb[i,1]),min(y1,bb[i,3]+1)):
                dy=y+.5-uv[i,1]
                for x in range(max(x0,bb[i,0]),min(x1,bb[i,2]+1)):
                    tr=Tr[y-y0,x-x0]
                    if tr<.004: continue
                    dx=x+.5-uv[i,0]; e=inv[i,0]*dx*dx+2*inv[i,1]*dx*dy+inv[i,2]*dy*dy
                    if e>12: continue
                    a=min(o[i]*np.exp(-.5*e),.999); w=a*tr
                    img[y,x,0]+=w*c[i,0]; img[y,x,1]+=w*c[i,1]; img[y,x,2]+=w*c[i,2]; n=tr*(1-a)
                    if tr>.5 and n<=.5: D[y,x]=z[i]
                    if n<.004: left-=1
                    Tr[y-y0,x-x0]=n
            if left<=0: break
        for y in range(y0,y1):
            for x in range(x0,x1): A[y,x]=1-Tr[y-y0,x-x0]
    return img,A,D
def render(G,c2w,fx,fy,cx,cy,W,H,near=.12):
    R=c2w[:3,:3].astype(np.float32);C=c2w[:3,3].astype(np.float32); P=(G['X']-C)@R; z=P[:,2]; k=(z>near)&(abs(P[:,0])<z*(cx+W*.3+60)/fx*1.3)&(abs(P[:,1])<z*(cy+H*.3+60)/fy*1.3); idx=np.where(k)[0]; idx=idx[np.argsort(z[idx])]
    P=P[idx]; z=P[:,2]; u=P[:,0]/z*fx+cx; v=P[:,1]/z*fy+cy; S=R.T@G['cov'][idx]@R; J=np.zeros((len(idx),2,3),np.float32); J[:,0,0]=fx/z;J[:,1,1]=fy/z;J[:,0,2]=-fx*P[:,0]/z**2;J[:,1,2]=-fy*P[:,1]/z**2
    s=J@S@J.transpose(0,2,1); a,b,d=s[:,0,0]+.1,s[:,0,1],s[:,1,1]+.1; det=a*d-b*b; rx=3.4*np.sqrt(a); ry=3.4*np.sqrt(d)
    bb=np.stack([np.floor(u-rx),np.floor(v-ry),np.ceil(u+rx),np.ceil(v+ry)],1); m=(bb[:,2]>=0)&(bb[:,3]>=0)&(bb[:,0]<W)&(bb[:,1]<H)&(det>0)&(rx<4*W); idx=idx[m]
    bb=np.clip(bb[m],0,[W-1,H-1,W-1,H-1]).astype(np.int32); dr=G['X'][idx]-C; dr/=np.linalg.norm(dr,axis=1,keepdims=True); sh=G['sh'][idx]; col=np.maximum(np.einsum('nk,nkc->nc',basis(dr,sh.shape[1]),sh)+.5,0).astype(np.float32)
    im,A,D=_splat(np.stack([u,v],1)[m].astype(np.float32),(np.stack([d,-b,a],1)/det[:,None])[m].astype(np.float32),bb,z[m].astype(np.float32),G['o'][idx],col,W,H,32)
    return np.clip(im,0,1),A,D
