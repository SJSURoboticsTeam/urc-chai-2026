import sys; from common import *; from covis import overlap
s=sys.argv[1]; F=load(s); O=overlap(F,F); O=np.maximum(O,O.T); np.save(f'{ROOT}/work/covis_{s}.npy',O)
nm=lambda f:f"{s}_{f['index']:06d}"; P=set()
N=len(F); K=16
for i in range(N):
    Q=O[i].copy(); Q[i]=0
    for j in np.argsort(-Q)[:K]:
        if Q[j]>.12: P.add((min(i,j),max(i,j)))
    # long-range (loop-closing) neighbours too, not just the most redundant ones
    far=[j for j in np.argsort(-Q) if abs(i-j)>N//6 and Q[j]>.2][:5]
    P|={(min(i,j),max(i,j)) for j in far}
    if i+1<N: P.add((i,i+1))
open(f'{ROOT}/work/pairs_{s}.txt','w').writelines(f'{nm(F[i])} {nm(F[j])}\n' for i,j in sorted(P)); print(s,len(P))
