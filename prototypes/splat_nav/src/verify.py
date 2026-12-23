"""Geometric verification of a pose: does measured depth land on mapped surfaces? Tolerates changed objects, rejects wrong places."""
import numpy as np; from scipy.spatial import cKDTree
class Verifier:
    def __init__(s,cloud): s.t=cKDTree(cloud)
    def score(s,T,K,depth,W,n=1500,tol=.07):
        k=depth.shape[1]/W; v,u=np.where((depth>.3)&(depth<4))
        if len(v)<200: return np.nan
        i=np.linspace(0,len(v)-1,min(n,len(v))).astype(int); v,u=v[i],u[i]; z=depth[v,u]; X=np.stack([((u+.5)/k-K[0,2])/K[0,0]*z,((v+.5)/k-K[1,2])/K[1,1]*z,z],1)@T[:3,:3].T+T[:3,3]
        return float(np.mean(s.t.query(X,distance_upper_bound=tol,workers=3)[0]<tol))
