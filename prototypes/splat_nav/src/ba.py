"""Bundle adjustment: reprojection + LiDAR depth + ARKit relative/absolute priors. Saves refined poses + metric 3D landmarks."""
import sys,time,cv2; from common import *; from scipy.spatial.transform import Rotation as Ro
from scipy.sparse import coo_matrix; from scipy.sparse.csgraph import connected_components
def skew(p): z=np.zeros(len(p));x,y,w=p.T; return np.stack([np.stack([z,-w,y],1),np.stack([w,z,-x],1),np.stack([-y,x,z],1)],1)
def exp(w): return Ro.from_rotvec(w).as_matrix()
def tracks(s,F,M):
    KP=[np.load(f"{ROOT}/work/feat/{s}_{f['index']:06d}.npz")['kp'] for f in F]; off=np.r_[0,np.cumsum([len(k) for k in KP])]
    dc=[depth(f) for f in F]; LF=[lift(f,k,d) for f,k,d in zip(F,KP,dc)]
    ii,jj=[],[];used=0
    for k in M.files:
        a,b=[int(x[-6:]) for x in k.split('|')]; m=M[k]
        if len(m)<15: continue
        pa,pb=KP[a][m[:,0]],KP[b][m[:,1]]
        n1=(pa-[F[a]['cx'],F[a]['cy']])/F[a]['fx']; n2=(pb-[F[b]['cx'],F[b]['cy']])/F[b]['fx']
        E,ok=cv2.findEssentialMat(n1,n2,np.eye(3),method=cv2.USAC_MAGSAC,prob=.9999,threshold=3/2550.)
        if ok is None or ok.sum()<12: continue
        ok=ok.ravel()>0
        # gate against ARKit+LiDAR (generous: drift is < ~20cm)
        X=LF[a][m[:,0]]; T=np.linalg.inv(F[b]['c2w'])@F[a]['c2w']; q=X@T[:3,:3].T+T[:3,3]; Y=LF[b][m[:,1]]
        with np.errstate(invalid='ignore'): bad=np.linalg.norm(q-Y,axis=1)>.35
        ok&=~bad
        if ok.sum()<12: continue
        ii.append(m[ok,0]+off[a]); jj.append(m[ok,1]+off[b]); used+=1
    ii,jj=np.concatenate(ii),np.concatenate(jj); N=off[-1]
    _,lab=connected_components(coo_matrix((np.ones(len(ii)),(ii,jj)),shape=(N,N)),directed=False)
    node=np.unique(np.r_[ii,jj]); cam=np.searchsorted(off,node,side='right')-1; L=np.unique(lab[node],return_inverse=True)[1]
    key=L*10000+cam; _,inv,c=np.unique(key,return_inverse=True,return_counts=True); badt=np.zeros(L.max()+1,bool); badt[L[c[inv]>1]]=True
    keep=~badt[L]; node,cam,L=node[keep],cam[keep],np.unique(L[keep],return_inverse=True)[1]
    uv=np.concatenate(KP)[node]; Xl=np.concatenate(LF)[node]
    print(f'{s}: pairs used {used}/{len(M.files)} obs {len(node)} tracks {L.max()+1} (dropped {badt.sum()} conflicting) mean len {len(node)/(L.max()+1):.2f}')
    return cam,L,uv,Xl,node-off[cam]
def project(R,C,X,cam,g,I):
    p=np.einsum('nji,nj->ni',R[cam],X-C[cam]); n=p[:,:2]/p[:,2:]; r2=(n**2).sum(1); f=I[cam,0]*np.exp(g[0]); d=1+g[1]*r2+g[2]*r2*r2
    return p,n,r2,f,d,(f*d)[:,None]*n+I[cam,1:]
def solve(F,cam,pt,uv,Zl,X,use_depth=True,iters=30,init=None):
    n=len(F);R0=np.array([f['c2w'][:3,:3] for f in F]);C0=np.array([f['c2w'][:3,3] for f in F]);R,C=(R0.copy(),C0.copy()) if init is None else (init[:,:3,:3].copy(),init[:,:3,3].copy());g=np.zeros(3)
    I=np.array([[f['fx'],f['cx'],f['cy']] for f in F]); m=X.shape[0]; D=6*n+3; lam=1e-4
    has=np.isfinite(Zl)&use_depth; sz=.008+.008*np.nan_to_num(Zl)**1.5
    tm=np.einsum('nji,nj->ni',R0[:-1],C0[1:]-C0[:-1]); dRm=np.einsum('nji,njk->nik',R0[:-1],R0[1:])
    st=.02+.03*np.linalg.norm(tm,axis=1); sr=np.radians(.4+.01*np.degrees(np.linalg.norm(Ro.from_matrix(dRm).as_rotvec(),axis=1)))
    def res(R,C,X,g,sp):
        p,nn,r2,f,d,u=project(R,C,X[pt],cam,g,I); e=(u-uv)/sp; ez=np.where(has,(p[:,2]-np.nan_to_num(Zl))/sz,0)
        s=(e**2).sum(1); we=1/(1+s/4)**1; wz=1/(1+ez**2/4)    # Cauchy
        cost=2*np.log1p(s/4).sum()+2*np.log1p(ez**2/4).sum()
        dR=np.einsum('nji,njk->nik',R[:-1],R[1:]); rr=Ro.from_matrix(np.einsum('nji,njk->nik',dRm,dR)).as_rotvec()/sr[:,None]
        rt=(np.einsum('nji,nj->ni',R[:-1],C[1:]-C[:-1])-tm)/st[:,None]
        wr=1/(1+(rr**2).sum(1)/9); wt=1/(1+(rt**2).sum(1)/9); ar=Ro.from_matrix(np.einsum('nji,njk->nik',R0,R)).as_rotvec()/np.radians(2); ac=(C-C0)/.2
        cost+=.5*(9*np.log1p((rr**2).sum(1)/9)).sum()+.5*(9*np.log1p((rt**2).sum(1)/9)).sum()+.5*(ar**2).sum()+.5*(ac**2).sum()+.5*((g/[.004,.05,.05])**2).sum()
        return cost,(p,nn,r2,f,d,e,ez,we,wz,rr,rt,wr,wt,ar,ac,dR)
    for it in range(iters):
        sp=max(1.5,(12 if init is None else 3)*.7**it); c0,(p,nn,r2,f,d,e,ez,we,wz,rr,rt,wr,wt,ar,ac,dR)=res(R,C,X,g,sp)
        z=p[:,2]; Jn=np.zeros((len(p),2,3)); Jn[:,0,0]=Jn[:,1,1]=1/z; Jn[:,:,2]=-nn/z[:,None]
        dd=2*g[1]+4*g[2]*r2; Jd=d[:,None,None]*np.eye(2)+dd[:,None,None]*nn[:,:,None]*nn[:,None,:]
        Jp=(f/sp)[:,None,None]*(Jd@Jn); J3=np.concatenate([Jp,np.zeros((len(p),1,3))],1); J3[:,2,2]=np.where(has,1/sz,0)
        W=np.stack([we,we,wz],1); r=np.concatenate([e,ez[:,None]],1); Rt=R[cam].transpose(0,2,1)
        JX=J3@Rt; Jc=np.concatenate([J3@skew(p),-JX],2); fn=(f/sp)[:,None]*nn; Jg=np.zeros((len(p),3,3)); Jg[:,:2,0]=fn*d[:,None]; Jg[:,:2,1]=fn*r2[:,None]; Jg[:,:2,2]=fn*(r2**2)[:,None]
        WX=JX*W[:,:,None]; V=np.zeros((m,3,3)); np.add.at(V,pt,JX.transpose(0,2,1)@WX); bx=np.zeros((m,3)); np.add.at(bx,pt,np.einsum('nki,nk->ni',WX,r))
        H=np.zeros((D,D)); b=np.zeros(D); Jall=np.concatenate([Jc,Jg],2); WJ=Jall*W[:,:,None]; Hc=Jall.transpose(0,2,1)@WJ; bc=np.einsum('nki,nk->ni',WJ,r)
        idx=np.concatenate([cam[:,None]*6+np.arange(6),np.broadcast_to(6*n+np.arange(3),(len(p),3))],1)
        np.add.at(H,(idx[:,:,None],idx[:,None,:]),Hc); np.add.at(b,idx,bc)
        for i in range(n-1):
            A=np.zeros((6,12)); A[:3,:3]=-dR[i].T/sr[i]; A[:3,6:9]=np.eye(3)/sr[i]; q=R[i].T@(C[i+1]-C[i]); A[3:,:3]=skew(q[None])[0]/st[i]; A[3:,3:6]=-R[i].T/st[i]; A[3:,9:]=R[i].T/st[i]
            w=np.r_[[wr[i]]*3,[wt[i]]*3]; sl=slice(6*i,6*i+12); H[sl,sl]+=A.T@(A*w[:,None]); b[sl]+=A.T@(w*np.r_[rr[i],rt[i]])
        dg=np.arange(6*n).reshape(n,6); H[dg[:,:3],dg[:,:3]]+=1/np.radians(2)**2; b[dg[:,:3]]+=ar/np.radians(2); H[dg[:,3:],dg[:,3:]]+=25; b[dg[:,3:]]+=ac/.2
        gs=np.array([.004,.05,.05]); H[range(6*n,D),range(6*n,D)]+=1/gs**2; b[6*n:]+=g/gs**2
        E=Jall.transpose(0,2,1)@WX  # obs-level 9x3
        ok=False
        for _ in range(6):
            Vd=V+np.eye(3)*(1e-6+lam*np.trace(V,axis1=1,axis2=2)[:,None,None]/3); Vi=np.linalg.inv(Vd)
            # Schur via sparse  E V^-1 E^T
            rows=np.repeat(idx,3,1).ravel(); cols=(pt[:,None,None]*3+np.arange(3)[None,None]).repeat(9,1).ravel(); Es=coo_matrix((E.ravel(),(rows,cols)),shape=(D,3*m)).tocsr()
            a=np.arange(m)[:,None,None]*3; Vs=coo_matrix((Vi.ravel(),((a+np.arange(3)[:,None]+np.zeros((1,3),int)).ravel(),(a+np.arange(3)[None]+np.zeros((3,1),int)).ravel())),shape=(3*m,3*m)).tocsr()
            EV=Es@Vs; S=H-(EV@Es.T).toarray(); S[np.diag_indices(D)]+=lam*np.diag(H); dx=-np.linalg.solve(S,b-EV@bx.ravel()); dX=-np.einsum('nij,nj->ni',Vi,bx+(Es.T@dx).reshape(m,3))
            R2=R@exp(dx[:6*n].reshape(n,6)[:,:3]); C2=C+dx[:6*n].reshape(n,6)[:,3:]; X2=X+dX; g2=g+dx[6*n:]; c1=res(R2,C2,X2,g2,sp)[0]
            if c1<c0: ok=True; lam=max(lam/5,1e-8); break
            lam*=10
        if not ok: break
        R,C,X,g=R2,C2,X2,g2
        if sp==1.5 and (c0-c1)/c0<1e-5: break
    p,*_,u=project(R,C,X[pt],cam,g,I); err=np.linalg.norm(u-uv,axis=1); return R,C,X,g,err,p[:,2]
def run(s,tag,use_depth=True):
    t=time.time(); F=load(s); M=np.load(f'{ROOT}/work/{tag}_0.npz'); cam,pt,uv,Xl,kpi=tracks(s,F,M)
    Zl=Xl[:,2]; m=pt.max()+1; R0=np.array([f['c2w'] for f in F]); W=np.einsum('nij,nj->ni',R0[cam,:3,:3],Xl)+R0[cam,:3,3]
    ok=np.isfinite(Zl); X=np.zeros((m,3)); c=np.zeros(m); np.add.at(X,pt[ok],W[ok]); np.add.at(c,pt[ok],1); X/=np.maximum(c,1)[:,None]
    keep=(c>0)[pt]
    for rnd in range(3):
        cam,pt,uv,Zl,kpi=cam[keep],pt[keep],uv[keep],Zl[keep],kpi[keep]; u,pt=np.unique(pt,return_inverse=True); X=X[u]
        cnt=np.bincount(pt); k2=cnt[pt]>=2; cam,pt,uv,Zl,kpi=cam[k2],pt[k2],uv[k2],Zl[k2],kpi[k2]; u,pt=np.unique(pt,return_inverse=True); X=X[u]
        R,C,X,g,err,z=solve(F,cam,pt,uv,Zl,X,use_depth,30 if rnd==0 else 12,init=c2w if rnd else None)
        c2w=np.tile(np.eye(4),(len(F),1,1)); c2w[:,:3,:3]=R; c2w[:,:3,3]=C
        ez=np.abs(z-Zl); print(f' round {rnd}: obs {len(cam)} pts {len(X)} reproj px(4K) med {np.median(err):.2f} p90 {np.percentile(err,90):.2f} | depth resid med {np.nanmedian(ez)*1000:.1f}mm signed {np.nanmedian(z-Zl)*1000:+.1f}mm | f x{np.exp(g[0]):.5f} k1 {g[1]:+.4f} k2 {g[2]:+.4f} | {time.time()-t:.0f}s',flush=True)
        keep=(err<[12,6,6][rnd])&(z>.1)&~(ez>.25)
    G=load(s); dC=np.linalg.norm(C-np.array([f['c2w'][:3,3] for f in G]),axis=1); print(f' correction to ARKit: median {np.median(dC)*100:.1f}cm max {dC.max()*100:.1f}cm; obs/frame min {np.bincount(cam,minlength=len(G)).min()} frames<30obs {np.where(np.bincount(cam,minlength=len(G))<30)[0]}')
    I=np.array([[f['fx'],f['cx'],f['cy']] for f in G]); I[:,0]*=np.exp(g[0])
    np.savez(f'{ROOT}/work/ba_{s}{"" if use_depth else "_nodepth"}.npz',c2w=c2w,I=I,dist=g[1:],X=X,cam=cam[keep],pt=pt[keep],uv=uv[keep],kpi=kpi[keep],err=err[keep])
if __name__=='__main__': run(sys.argv[1],sys.argv[2],len(sys.argv)<4)
