"""Local obstacle map + planner for the rover. numpy/scipy only (runs in the robot's container). Ground frame: x,y metres, z up.
Static map = prior that live depth can overrule both ways: new objects appear, removed objects clear."""
import numpy as np; from scipy.ndimage import distance_transform_edt as edt; from scipy.sparse import coo_matrix; from scipy.sparse.csgraph import dijkstra
class World:
    HARD=.145; SOFT=.30                    # wheels are 21.4 cm wide overall, body ~30 cm long
    def __init__(s,z,Tbc,n=1600,seed=0):
        s.T=Tbc                            # base<-camera optical (measured height + floor-fit pitch/roll)
        up=2; s.lo,s.rs=z['lo'],float(z['rs'])/up; s.floor=np.kron(z['floor'],np.ones((up,up)))>0; s.static=np.kron(z['static'],np.ones((up,up)))>0      # 2 cm cells: 4 cm ones hide openings the robot fits through
        s.L=np.where(s.static,2.,-1.).astype(np.float32); s.H,s.W=s.L.shape; s.near=None; s.t_depth=-1e9; s.valid=0.
        # PRM: roadmap over all mapped floor, built once; edges are (in)validated against the live obstacle field at every query
        rng=np.random.default_rng(seed); yy,xx=np.where(s.floor); i=rng.integers(len(xx),size=n); s.V=s.xy(np.stack([xx[i],yy[i]],1)+rng.uniform(-.5,.5,(n,2)))
        from scipy.spatial import cKDTree; d,j=cKDTree(s.V).query(s.V,k=15,distance_upper_bound=.8); a=np.repeat(np.arange(n),14); b=j[:,1:].ravel(); k=np.isfinite(d[:,1:].ravel())&(a<b); s.E=np.stack([a[k],b[k]],1)
    def ij(s,p): return np.floor((np.asarray(p)-s.lo)/s.rs).astype(int)
    def xy(s,c): return (np.asarray(c)+.5)*s.rs+s.lo
    def depth_points(s,d,K,st=4):
        v,u=np.mgrid[2:d.shape[0]:st,2:d.shape[1]:st]; z=d[v,u]; ray=np.stack([(u-K[0,2])/K[0,0],(v-K[1,2])/K[1,1],np.ones(z.shape)],-1)@s.T[:3,:3].T; return ray*z[...,None]+s.T[:3,3],z,ray
    @staticmethod
    def solid(d,st=4):
        """False on depth edges: there the camera invents points hanging behind an object ("flying pixels"). Used for the map only; the reactive corridor check in near_only() keeps them."""
        from scipy.ndimage import maximum_filter,minimum_filter; hi=maximum_filter(np.where(d>0,d,0),5); lo=minimum_filter(np.where(d>0,d,99),5); return ((hi-lo)<.05+.04*d)[2:d.shape[0]:st,2:d.shape[1]:st]
    def near_only(s,d,K):
        X,z,_=s.depth_points(d,K); h=X[...,2]; s.near=X[(z>.2)&(z<2.6)&(h>.03+.012*z*z)&(h<.32)][:,:2]
    def observe(s,t,pose,d,K):
        """pose: x,y,yaw of the base when the depth image (metres, 0=invalid) was taken."""
        X,z,ray=s.depth_points(d,K); ok=(z>.2)&(z<2.6); h=X[...,2]; raw=ok&(h>.03+.012*z*z)&(h<.32); hit=raw&s.solid(d); c,n=np.cos(pose[2]),np.sin(pose[2]); R=np.array([[c,-n],[n,c]])
        P=X[hit][:,:2]; s.near=X[raw][:,:2]; s.t_depth=t; s.valid=float((z[X.shape[0]//2:]>0).mean()); G=np.zeros((s.H,s.W),np.int32); F=np.zeros((s.H,s.W),np.int32)
        def add(A,Q):
            i=s.ij(Q@R.T+pose[:2]); m=(i>=0).all(1)&(i[:,0]<s.W)&(i[:,1]<s.H); np.add.at(A,(i[m,1],i[m,0]),1)
        if len(P): add(G,P)
        # a ray that ends beyond d proves the low band at d is empty
        zz=np.arange(.25,2.5,s.rs)[:,None]; o=ok[::2,::2]; zc=z[::2,::2][o][None]; q=ray[::2,::2][o]; hh=s.T[2,3]+q[None,:,2]*zz; f=(zz<zc-.12-.03*zc**2)&(hh>.015)&(hh<.11); a,b=np.where(f)
        if len(a): add(F,q[b,:2]*zz[a,0][:,None]+s.T[:2,3])
        hits=(G>=3)&(G>.5*F); s.L[hits]+=.9; s.L[(F>=2)&~hits]-=.35; np.clip(s.L,-3,4,out=s.L)
    def blocked(s): return (s.L>.5)
    def plan_blocked(s,pose,far=1.5):
        """For route planning only: an isolated single live cell seen from afar is depth noise. It counts again once within `far` m, and always counts for the collision checks."""
        from scipy.ndimage import label
        occ=s.blocked(); l,n=label(occ,np.ones((3,3))); one=np.bincount(l.ravel(),minlength=n+1)<=3; one[0]=False; yy,xx=np.where(one[l]&~s.static); q=s.xy(np.stack([xx,yy],1)); k=np.hypot(*(q-pose[:2]).T)>far; occ=occ.copy(); occ[yy[k],xx[k]]=False; return occ
    def costmap(s,pose):
        occ=s.plan_blocked(pose); D=edt(~occ)*s.rs; free=(D>s.HARD)&s.floor; yy,xx=np.mgrid[:s.H,:s.W]; q=s.xy(np.stack([xx,yy],-1)); me=np.hypot(q[...,0]-pose[0],q[...,1]-pose[1])<.22; free|=me&~occ&(D>.06); C=1+1.5*np.clip((s.SOFT-D)/(s.SOFT-s.HARD),0,1.2)**2; return free,C,D
    def _edges(s,A,B,free,C):
        """-> (valid, cost) of straight segments, sampled every half cell."""
        L=np.hypot(*(B-A).T); n=max(2,int(np.ceil(L.max()/(s.rs*.5)))) if len(L) else 2; f=np.linspace(0,1,n)[None,:,None]; i=s.ij(A[:,None]*(1-f)+B[:,None]*f); ins=(i>=0).all(-1)&(i[...,0]<s.W)&(i[...,1]<s.H); i=np.where(ins[...,None],i,0); return (free[i[...,1],i[...,0]]&ins).all(1),L*C[i[...,1],i[...,0]].mean(1)
    def _grid(s,q,g,free,C,tol):
        H,W=s.H,s.W; idx=np.arange(H*W).reshape(H,W); r,c,w=[],[],[]
        for dy,dx in((0,1),(1,0),(1,1),(1,-1)):
            a=(slice(0,H-dy),slice(max(0,-dx),W-max(0,dx))); b=(slice(dy,H),slice(max(0,dx),W+min(0,dx))); m=free[a]&free[b]; r.append(idx[a][m]); c.append(idx[b][m]); w.append((np.hypot(dx,dy)*(C[a]+C[b])/2)[m])
        i=s.ij(q); dist,pre=dijkstra(coo_matrix((np.concatenate(w),(np.concatenate(r),np.concatenate(c))),shape=(H*W,H*W)).tocsr(),directed=False,indices=i[1]*W+i[0],return_predecessors=True)
        yy,xx=np.mgrid[:H,:W]; X=s.xy(np.stack([xx,yy],-1)).reshape(-1,2); e=np.hypot(*(X-g).T); e[~np.isfinite(dist)]=np.inf; k=int(np.argmin(e))
        if not e[k]<=tol: return None,'no route (closest %.2f m)'%e[k]
        m=float(e[k]); P=[]
        while k>=0: P.append(X[k]); k=pre[k]
        return np.array([q]+P[::-1][1:]),m
    def plan(s,pose,goal,tol=.25):
        """PRM query -> (path Nx2, miss distance) or (None, reason). Ends up to tol short if the exact goal is occupied."""
        free,C,D=s.costmap(pose); q=np.asarray(pose[:2],float); g=np.asarray(goal[:2],float); i=s.ij(q)
        if not(0<=i[0]<s.W and 0<=i[1]<s.H) or not free[i[1],i[0]]: return None,'robot inside obstacle'
        # narrow passages: add the ridge of the clearance field (gap centrelines) as extra roadmap nodes for this query
        from scipy.ndimage import maximum_filter; from scipy.spatial import cKDTree; my,mx=np.where(free&(D<.5)&(D>=maximum_filter(D,7)-1e-6)); M=s.xy(np.stack([mx,my],1)); M=M[np.random.default_rng(0).permutation(len(M))[:900]]; W=np.r_[s.V,M]; n=len(W); xe=np.zeros((0,2),int)
        if len(M): dd,jj=cKDTree(W).query(M,k=13,distance_upper_bound=.7); aa=np.repeat(np.arange(len(M))+len(s.V),12); bb=jj[:,1:].ravel(); kk=np.isfinite(dd[:,1:].ravel()); xe=np.stack([aa[kk],bb[kk]],1); xe=np.unique(np.sort(xe,1),axis=0)
        V=np.r_[W,[q,g]]; near=lambda p,r:np.where(np.hypot(*(W-p).T)<r)[0]; a,b=near(q,1.),near(g,1.); E=np.r_[s.E,xe,np.stack([a,np.full(len(a),n)],1),np.stack([b,np.full(len(b),n+1)],1),[[n,n+1]]]; ok,c=s._edges(V[E[:,0]],V[E[:,1]],free,C); E,c=E[ok],c[ok]
        dist,pre=dijkstra(coo_matrix((c,(E[:,0],E[:,1])),shape=(n+2,n+2)).tocsr(),directed=False,indices=n,return_predecessors=True); e=np.hypot(*(V-g).T); e[~np.isfinite(dist)]=np.inf; k=int(np.argmin(e))
        s.how='prm'
        if e[k]>tol:                       # PRM is only probabilistically complete: confirm with an exhaustive grid search before giving up
            P,m=s._grid(q,g,free,C,tol); s.how='grid'
            if P is None: return None,m
        else:
            P=[]; m=float(e[k])
            while k>=0: P.append(V[k]); k=pre[k]
            P=np.array(P[::-1])
        j=0; S=[P[0]]     # shortcut, only where it does not cut clearance
        while j<len(P)-1:
            for h in range(len(P)-1,j,-1):
                o1,c1=s._edges(P[j:j+1],P[h:h+1],free,C); 
                if h==j+1 or (o1[0] and c1[0]<=1.05*s._edges(P[j:h],P[j+1:h+1],free,C)[1].sum()): break
            S.append(P[h]); j=h
        S=np.array(S); out=[S[:1]]
        for u,v in zip(S[:-1],S[1:]): k=max(1,int(np.hypot(*(v-u))/.03)); out.append(u+(v-u)*np.arange(1,k+1)[:,None]/k)
        return np.concatenate(out),m
    def corridor_clear(s,dist=.30,half=.145):
        """Reactive check on the newest depth image alone, independent of localization."""
        if s.near is None or not len(s.near): return True
        P=s.near; return ((P[:,0]>.15)&(P[:,0]<.18+dist)&(abs(P[:,1])<half)).sum()<4
wrap=lambda a:(a+np.pi)%(2*np.pi)-np.pi
def follow(pose,path,vmax=.12,wmax=.35,look=.20):
    """Forward-only: the sensors face forward, so never strafe or reverse. Returns v,w,remaining."""
    d=np.hypot(*(path-pose[:2]).T); i=int(d.argmin()); rem=float(np.hypot(*np.diff(path[i:],axis=0).T).sum()) if i<len(path)-1 else 0.; j=i
    while j<len(path)-1 and d[j]<look: j+=1
    b=wrap(np.arctan2(*(path[j]-pose[:2])[::-1])-pose[2]); v=0. if abs(b)>.45 else vmax*np.cos(b)*min(1,max(.35,(rem+.05)/.3)); return v,float(np.clip(1.6*b,-wmax,wmax)),rem+float(d[i])
