"""atlas/<scene>.npz : keyframes + persistent metric cloud. Add a scene or another session by editing SCENES (first scan defines the map frame)."""
import sys; from localize import *; from align import corr,ransac; from plyfile import PlyData; from floor import fit_floor
SCENES=json.load(open(f'{ROOT}/scenes.json'))
def seen_through(P,F,T):
    see=np.zeros(len(P),int); agr=np.zeros(len(P),int)
    for f in F:
        d,c=depth(f); A=T@f['c2w']; q=(P-A[:3,3])@A[:3,:3]; z=np.maximum(q[:,2],1e-3); k=1/15; a=(q[:,0]/z*f['fx']+f['cx'])*k; b=(q[:,1]/z*f['fy']+f['cy'])*k; i=np.where((q[:,2]>.3)&(q[:,2]<4)&(a>=1)&(a<255)&(b>=1)&(b<143))[0]; u,v=a[i].astype(int),b[i].astype(int); r=d[v,u]-z[i]; h=c[v,u]==2; see[i]+=h&(r>.15); agr[i]+=h&(abs(r)<.07)
    return (see>=2)&(see>2*agr)
def build(name):
    S=SCENES[name]; ref=S[0]; Ts=[(ref,np.eye(4))]; rd=lambda s:np.stack([PlyData.read(f'{ROOT}/work/{s}_lidar.ply')['vertex'][k] for k in 'xyz'],1).astype(float)
    for s in S[1:]:
        P,Y,_=corr(np.load(f'{ROOT}/work/m_x_{s}__{ref}_0.npz'),refined(s)[0],refined(ref)[0],{}); Tq,e=ransac(P,Y,.08); q=np.mean(e<.08); print(f'  {s} -> {ref}: {q:.0%} of {len(P)} matches agree, median {np.median(e[e<.08])*100:.1f}cm')
        if q<.5 or (e<.08).sum()<500: raise SystemExit(f'{s} does not align with {ref}: is it really the same place?')
        np.save(f'{ROOT}/work/T_map_{s}.npy',Tq); Ts.append((s,Tq))
    C=[rd(s)@T[:3,:3].T+T[:3,3] for s,T in Ts]; keep=[]
    for i,P in enumerate(C):
        g=np.zeros(len(P),bool)
        for j,(s,T) in enumerate(Ts):
            if i!=j: g|=seen_through(P,[f for f in refined(s)[0] if f['obs']>=30],T)
        keep.append(P[~g]); print(f'{name}/{Ts[i][0]}: {g.mean():.1%} of surface gone/moved in the other session')
    C=np.concatenate(keep); C=C[np.unique(np.floor(C/.025).astype(int),axis=0,return_index=True)[1]]; M=Map(Ts); fy=float(fit_floor(C)[0][2])
    os.makedirs(f'{ROOT}/atlas',exist_ok=True); M.save(f'{ROOT}/atlas/{name}.npz',C,floor_y=fy); print(f'{name}: {len(M.kf)} keyframes, {sum(np.isfinite(k["X"][:,0]).sum() for k in M.kf)/1e3:.0f}k landmarks, cloud {len(C)/1e3:.0f}k, floor y {fy:.3f}, {os.path.getsize(f"{ROOT}/atlas/{name}.npz")/1e6:.0f} MB')
if __name__=='__main__':
    for n in sys.argv[1:] or SCENES: build(n)
