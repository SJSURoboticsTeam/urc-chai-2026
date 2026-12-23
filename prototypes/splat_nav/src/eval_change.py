"""Night-only map meets the same room by day, months^W hours later with moved objects. Adapt on even frames using ONLY own estimates; test on odd frames."""
import sys; from localize import *; import eval_loc
eval_loc.Q,eval_loc.M=DAY,NIGHT; T=eval_loc.T_map_query(); W,H=1280,720; t0=time.time()
def view(s,f):
    im=cv2.resize(cv2.imread(f"{ROOT}/work/und_{s}/{f['index']:06d}.jpg")[:,:,::-1],(W,H),interpolation=cv2.INTER_AREA); K=np.array([[f['fx']/3,0,W/2],[0,f['fx']/3,H/2],[0,0,1.]]); d,c=depth(f); d=np.where(c==2,d,0).astype(np.float32); Kd=K*.2; Kd[2,2]=1; Ko=f['K']/15; Ko[2,2]=1
    return im,K,cv2.remap(d,*cv2.initUndistortRectifyMap(Ko,f['dist'],None,Kd,(256,144),cv2.CV_32FC1),cv2.INTER_NEAREST)
good=lambda r:r['ok'] and r['n']>=40 and r['ratio']>.25
if __name__=='__main__':
    from verify import Verifier; from plyfile import PlyData; v=PlyData.read(f'{ROOT}/work/{NIGHT}_lidar.ply')['vertex']; V=Verifier(np.stack([v[k] for k in 'xyz'],1)); rej=[]
    F=[f for f in refined(DAY)[0] if f['obs']>=30 and f['index']!=99]; ad,te=F[0::2],F[1::4]; M=Map(NIGHT); L=Localizer(M)
    def test(tag):
        R=[]
        for f in te:
            r=L(*view(DAY,f),rot=upright_k(f['c2w'])); g=T@f['c2w']; R.append((np.linalg.norm(r['T'][:3,3]-g[:3,3])*100 if r['ok'] else np.inf,good(r)))
        R=np.array(R); a=R[:,1]>0; print(f'{tag}: n={len(R)} median {np.median(R[:,0]):.1f}cm <5cm {np.mean(R[:,0]<5):.0%} <10cm {np.mean(R[:,0]<10):.0%} >50cm {np.mean(R[:,0]>50):.0%} | gate accepts {a.mean():.0%}, worst accepted {R[a,0].max():.1f}cm  [{time.time()-t0:.0f}s]',flush=True)
    test('before adaptation'); todo=ad; err=[]
    for ps in range(2):
        rest=[]
        for f in todo:
            v=view(DAY,f); r=L(*v,rot=upright_k(f['c2w']))
            if not good(r): rest.append(f); continue
            sc=V.score(r['T'],v[1],v[2],W)
            if not sc>.5: rest.append(f); rej.append((f['index'],round(sc,2),round(np.linalg.norm(r['T'][:3,3]-(T@f['c2w'])[:3,3])*100,1))); continue
            M.observe(r['T'],v[1],v[2],W); M.add_keyframe(r['q'],r['T'],v[1],v[2],W); err.append(np.linalg.norm(r['T'][:3,3]-(T@f['c2w'])[:3,3])*100)
        todo=rest
    p=np.concatenate([M.persistence(j) for j in range(len(M.kf)) if 'added' not in M.kf[j]]); print(f'rejected by geometry check (idx,score,err cm): {rej}\nadapted: added {len(err)}/{len(ad)} views (own-pose error median {np.median(err):.1f}cm max {max(err):.1f}cm); {np.mean(p<.45):.1%} of old landmarks seen-through at least once, {np.mean(p<.25):.1%} retired, {np.mean(p>.7):.0%} confirmed still there')
    test('after adaptation ')
