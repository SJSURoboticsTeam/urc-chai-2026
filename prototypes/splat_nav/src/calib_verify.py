# how well does the depth score separate right from wrong poses, across sessions (day depth vs night cloud)?
from eval_change import *; from verify import Verifier; from plyfile import PlyData
v=PlyData.read(f'{ROOT}/work/{NIGHT}_lidar.ply')['vertex']; V=Verifier(np.stack([v[k] for k in 'xyz'],1)); rng=np.random.default_rng(0); F=[f for f in refined(DAY)[0] if f['obs']>=30 and f['index']!=99]; G,B,N=[],[],[]
P=[T@f['c2w'] for f in F]
for i,f in enumerate(F):
    _,K,d=view(DAY,f); G.append(V.score(P[i],K,d,W)); c=[j for j in range(len(F)) if np.linalg.norm(P[j][:3,3]-P[i][:3,3])>.5]
    B+= [V.score(P[j],K,d,W) for j in rng.choice(c,4)]
    Q=P[i].copy(); a=rng.uniform(0,2*np.pi); Q[:3,3]+=[.3*np.cos(a),0,.3*np.sin(a)]; N.append(V.score(Q,K,d,W))
G,B,N=[np.array(x)[np.isfinite(x)] for x in(G,B,N)]; print('correct pose score pct 5/10/25/50',np.percentile(G,[5,10,25,50]).round(2)); print('wrong place      pct 50/90/95/99',np.percentile(B,[50,90,95,99]).round(2)); print('30cm off         pct 50/90',np.percentile(N,[50,90]).round(2))
for t in(.4,.5,.6,.7): print(f' thr {t}: keeps correct {np.mean(G>t):.0%}, passes wrong place {np.mean(B>t):.1%}, passes 30cm-off {np.mean(N>t):.0%}')
