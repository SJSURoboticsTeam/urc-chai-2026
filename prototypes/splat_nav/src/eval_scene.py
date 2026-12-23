"""Which room am I in? Bedroom queries vs living-room map and day-living-room queries vs {night living room, bedroom}."""
from eval_change import *; from verify import Verifier
mk=lambda s:Map(s); A=Atlas(dict(living=mk(NIGHT),bedroom=mk(BED))); cl={k:Verifier(np.load(f'{ROOT}/atlas/{n}.npz')['cloud'].astype(float)) for k,n in(('living','living_room'),('bedroom','bedroom'))}
for s,true in((DAY,'living'),(BED,'bedroom')):
    F=[f for f in refined(s)[0] if f['obs']>=30][::5]; keep=None; R=[]
    if s==BED: m=A.maps['bedroom']; keep=(m.F,m.kf,m.bank)
    for f in F:
        if keep: i=[k for k,g in enumerate(keep[0]) if abs(g['index']-f['index'])>0]; m.F=[keep[0][k] for k in i]; m.kf=[keep[1][k] for k in i]; m.bank=keep[2][torch.tensor(i,device=DEV)]
        im,K,d=view(s,f); r=A(im,K,d,rot=upright_k(f['c2w'])); ok=good(r) and cl[r['scene']].score(r['T'],K,d,W)>.5; R.append((r['scene']==true,ok))
    R=np.array(R); print(f'{true}: n={len(R)} right room (best guess) {R[:,0].mean():.0%} | accepted {R[:,1].mean():.0%}, wrong room among accepted {int((R[:,1]&~R[:,0]).sum())}')
