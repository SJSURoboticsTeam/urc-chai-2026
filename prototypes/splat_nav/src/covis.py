import numpy as np
from common import *
def overlap(A,B,st=4,tol=.2):
    """O[i,j]: fraction of A_i's high-conf LiDAR points visible (depth-consistent) in B_j. Poses in shared frame."""
    DB=[depth(b) for b in B]; O=np.zeros((len(A),len(B)))
    for i,f in enumerate(A):
        d,c=depth(f); k=d.shape[1]/f['width']; v,u=np.mgrid[0:d.shape[0]:st,0:d.shape[1]:st]; z=d[v,u]; m=(c[v,u]>=1)&(z>.1)
        P=np.stack([((u+.5)/k-f['cx'])/f['fx']*z,((v+.5)/k-f['cy'])/f['fy']*z,z],-1)[m]
        if len(P)<50: continue
        W=P@f['c2w'][:3,:3].T+f['c2w'][:3,3]
        for j,g in enumerate(B):
            q=(W-g['c2w'][:3,3])@g['c2w'][:3,:3]; q=q[q[:,2]>.1]
            if len(q)<20: continue
            a=(q[:,0]/q[:,2]*g['fx']+g['cx'])*k; b=(q[:,1]/q[:,2]*g['fy']+g['cy'])*k
            ok=(a>=0)&(a<256)&(b>=0)&(b<144); r=DB[j][0][b[ok].astype(int),a[ok].astype(int)]-q[ok,2]
            O[i,j]=(abs(r)<tol).sum()/len(P)
    return O
