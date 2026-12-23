"""Robot-relevant test: only frames taken <0.5 m above the floor. (a) night-only map (true cross-session), (b) merged map, leave-one-out."""
import sys; from localize import *; import eval_loc
eval_loc.Q,eval_loc.M=DAY,NIGHT; T=eval_loc.T_map_query(); fl=json.load(open(f'{ROOT}/data/{DAY}/metadata.json'))['floorY']
F=[f for f in refined(DAY)[0] if f['obs']>=30 and f['c2w'][1,3]-fl<.5]; ids=[f['index'] for f in F]; print('low day frames',ids)
A=Map(NIGHT); B=Map([(NIGHT,np.eye(4)),(DAY,T)]); L=Localizer(A); W,H=1280,720; keep=B.F,B.kf,B.bank
for name in ('night-only','merged'):
    R=[]
    for f in F:
        if name=='merged':
            i=[k for k,g in enumerate(keep[0]) if not(g['scan']==DAY and g['index']==f['index'])]; B.F=[keep[0][k] for k in i]; B.kf=[keep[1][k] for k in i]; B.bank=keep[2][torch.tensor(i,device=DEV)]; L.m=B
        im=cv2.resize(cv2.imread(f"{ROOT}/work/und_{DAY}/{f['index']:06d}.jpg")[:,:,::-1],(W,H),interpolation=cv2.INTER_AREA); K=np.array([[f['fx']/3,0,W/2],[0,f['fx']/3,H/2],[0,0,1.]]); gt=T@f['c2w']; r=L(im,K,None,rot=upright_k(f['c2w']))
        R.append((f['index'],np.linalg.norm(r['T'][:3,3]-gt[:3,3])*100 if r['ok'] else np.inf,np.degrees(np.linalg.norm(Ro.from_matrix(r['T'][:3,:3].T@gt[:3,:3]).as_rotvec())) if r['ok'] else np.inf,r['n']))
    R=np.array(R); print(f'{name}: median {np.median(R[:,1]):.1f}cm {np.median(R[:,2]):.2f}deg <5cm {np.mean(R[:,1]<5):.0%} <10cm {np.mean(R[:,1]<10):.0%} >50cm {np.mean(R[:,1]>50):.0%}'); print('  ',[(int(a),round(b,1),int(d)) for a,b,c,d in R])
