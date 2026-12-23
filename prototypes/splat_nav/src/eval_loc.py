"""Cross-session localization: every frame of scan Q localized (independently, no prior) in the map of scan M, at D435-like resolution."""
import sys; from localize import *; from align import corr,ransac
Q,M=(sys.argv+[DAY,NIGHT])[1:3] if len(sys.argv)>2 else (DAY,NIGHT); splat=sys.argv[3] if len(sys.argv)>3 and sys.argv[3]!='-' else None; stride=int(sys.argv[4]) if len(sys.argv)>4 else 1; usedepth='nodepth' not in sys.argv
def T_map_query():
    FD,FN=refined(DAY)[0],refined(NIGHT)[0]; Mx=np.load(f'{ROOT}/work/m_cross0_0.npz'); P,Y,_=corr(Mx,FD,FN,{}); T,e=ransac(P,Y,.08); print('session alignment: inl<8cm',(e<.08).mean().round(3),'median err cm',(np.median(e[e<.08])*100).round(2)); return T if Q==DAY else np.linalg.inv(T)
if __name__=='__main__':
    T=T_map_query(); F=[f for f in refined(Q)[0] if f['obs']>=30][::stride]; L=Localizer(Map(M,splat)); W,H=1280,720; R=[]
    for f in F:
        im=cv2.imread(f"{ROOT}/work/und_{Q}/{f['index']:06d}.jpg")[:,:,::-1]; im=cv2.resize(im,(W,H),interpolation=cv2.INTER_AREA); K=np.array([[f['fx']/3,0,W/2],[0,f['fx']/3,H/2],[0,0,1.]])
        d,c=depth(f); d=np.where(c==2,d,0).astype(np.float32)   # LiDAR depth resampled to undistorted pinhole
        Kd=K*(256/W); Kd[2,2]=1; Ko=f['K']*(256/3840); Ko[2,2]=1; d=cv2.remap(d,*cv2.initUndistortRectifyMap(Ko,f['dist'],None,Kd,(256,144),cv2.CV_32FC1),cv2.INTER_NEAREST)
        gt=T@f['c2w']; r=L(im,K,d if usedepth else None,rot=upright_k(f['c2w'])); e=lambda A:(np.linalg.norm(A[:3,3]-gt[:3,3])*100,np.degrees(np.linalg.norm(Ro.from_matrix(A[:3,:3].T@gt[:3,:3]).as_rotvec())))
        R.append([f['index'],*(e(r['T1'])+e(r['T']) if r['ok'] else (np.inf,)*4),r['n'],r.get('ratio',0),r['t_feat'],r['t_match'],r.get('t_render',0)])
    R=np.array(R); np.save(f'{ROOT}/work/loc_{Q}_in_{M}{"_splat" if splat else ""}.npy',R)
    def rep(n,t,a): print(f' {n}: median {np.median(t):.1f}cm {np.median(a):.2f}deg | <5cm/2deg {np.mean((t<5)&(a<2)):.0%}  <10cm/5deg {np.mean((t<10)&(a<5)):.0%}  <25cm/5deg {np.mean((t<25)&(a<5)):.0%}  fail>50cm {np.mean(~(t<50)):.0%}')
    print(f'{Q} in {M}: {len(R)} frames, depth={usedepth}'); rep('keyframe PnP',R[:,1],R[:,2]); 
    if splat: rep('+ splat refine',R[:,3],R[:,4])
    c=(R[:,5]>=40)&(R[:,6]>.25); print(f' gate (>=40 inl, ratio>.25): accepts {c.mean():.0%}; of accepted >25cm wrong: {np.mean(R[c,3]>25):.1%}, max {R[c,3].max():.1f}cm'); print(' ms feat/match/render',np.median(R[2:,7:],0)*1000//1); print(' failures',[(int(r[0]),round(r[3],1),int(r[5])) for r in R if not r[3]<50])
