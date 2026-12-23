import sys; from common import *; from dataset import refined; from covis import overlap
s=sys.argv[1]; F,z=refined(s); G=load(s); d=np.array([np.linalg.norm(a['c2w'][:3,3]-b['c2w'][:3,3]) for a,b in zip(F,G)])
o=np.argsort(-d)[:8]; print(s,'largest corrections (idx,cm,obs):',[(int(i),round(d[i]*100,1),F[i]['obs']) for i in o]); print(' by quarter, median cm',[round(np.median(q)*100,1) for q in np.array_split(d,4)])
# independent check: LiDAR-to-LiDAR surface disagreement between overlapping frames (not used as a BA constraint directly)
from scipy.spatial import cKDTree
def cons(P):
    out=[];per=[[] for _ in P]; DC=[depth(f) for f in P]
    for i,f in enumerate(P):
        D,c=DC[i]; v,u=np.mgrid[2:144:5,2:256:5]; px=np.stack([(u.ravel()+.5)*15,(v.ravel()+.5)*15],1); X=lift(f,px,(D,c)); X=X[np.isfinite(X[:,0])]; W=X@f['c2w'][:3,:3].T+f['c2w'][:3,3]
        for j,g in enumerate(P):
            if abs(i-j)<5: continue
            q=(W-g['c2w'][:3,3])@g['c2w'][:3,:3]; q=q[q[:,2]>.2]
            if len(q)<40: continue
            a=q[:,:2]/q[:,2:]*g['fx']+[g['cx'],g['cy']]; ok=(a>15).all(1)&(a[:,0]<3825)&(a[:,1]<2145); 
            if ok.sum()<40: continue
            Y=lift(g,a[ok],DC[j]); r=abs(Y[:,2]-q[ok,2]); r=r[np.isfinite(r)&(r<.4)]
            if len(r)>60: m=np.median(r); out.append(m); per[i].append(m)
    return np.array(out),[np.median(p) if p else np.nan for p in per]
a,_=cons(G); b,p=cons(F); print(f' LiDAR cross-view disagreement: ARKit median {np.median(a)*1000:.1f} p90 {np.percentile(a,90)*1000:.1f}mm -> refined {np.median(b)*1000:.1f} p90 {np.percentile(b,90)*1000:.1f}mm'); p=np.array(p); print(' worst frames mm',[(int(i),round(p[i]*1000)) for i in np.argsort(-np.nan_to_num(p))[:6]])
