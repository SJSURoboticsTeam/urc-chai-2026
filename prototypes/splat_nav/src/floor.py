"""Floor = lowest large horizontal plane in the cloud. Returns height at origin, plane normal tilt."""
import numpy as np; from scipy.spatial import cKDTree
def fit_floor(C):
    from lidar_loc import normals
    P=C; N,pl=normals(P,cKDTree(P)); f=(abs(N[:,1])>.95)&(pl<.02); y=P[f,1]; b=np.arange(y.min()-.05,y.max()+.05,.02); h=np.convolve(np.histogram(y,b)[0],[1,1,1],'same'); c=(b[:-1]+b[1:])/2; i=np.where(h>.25*h[c<np.median(P[:,1])].max())[0][0]
    while i+1<len(h) and h[i+1]>h[i]: i+=1
    Q=P[f&(abs(P[:,1]-c[i])<.05)]
    for _ in range(5):
        A=np.c_[Q[:,0],Q[:,2],np.ones(len(Q))]; s=np.linalg.lstsq(A,Q[:,1],rcond=None)[0]; r=A@s-Q[:,1]; Q=Q[abs(r)<max(.015,2*np.median(abs(r)))]
    return s,len(Q),np.degrees(np.arctan(np.hypot(*s[:2]))),float(np.median(abs(r))),[(round(float(a),2),int(k)) for a,k in zip(c,h) if k>.25*h.max()][:12]
if __name__=='__main__':
    from common import ROOT
    for n in('living_room','bedroom'):
        z=np.load(f'{ROOT}/atlas/{n}.npz'); s,k,t,r,pk=fit_floor(z['cloud'].astype(float)); C=z['c2w'][:,1,3]; print(n,'floor y@origin %.3f'%s[2],'tilt %.2f deg'%t,'pts',k,'resid mm %.1f'%(r*1000),'| camera heights above floor min/med',(C.min()-s[2]).round(2),(np.median(C)-s[2]).round(2),'\n  horizontal-surface peaks',pk)
