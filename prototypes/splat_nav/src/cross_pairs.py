# rank day x night pairs by strict mutual-NN descriptor matches
import torch,time,sys; from common import *
Q,M=sys.argv[1:3]
torch.set_num_threads(4)
def L(s): return [torch.from_numpy(np.load(f"{ROOT}/work/feat/{s}_{f['index']:06d}.npz")['desc'])[:].float() for f in load(s)]
A,B=L(Q),L(M); rng=np.random.default_rng(0); sub=lambda X:[x[torch.from_numpy(rng.permutation(len(x))[:1500])].to('mps') for x in X]
A,B=sub(A),sub(B); S=np.zeros((len(A),len(B))); t=time.time(); BB=torch.stack([b[:min(map(len,B))] for b in B])
for i,a in enumerate(A):
    sim=torch.einsum('nd,bmd->bnm',a,BB); v,j=sim.max(2); w=sim.max(1).indices
    ok=(w.gather(1,j)==torch.arange(len(a),device='mps')[None])&(v>.75); S[i]=ok.sum(1).cpu().numpy()
np.save(f'{ROOT}/work/cross_score_{Q}__{M}.npy',S); o=np.argsort(-S.ravel())[:180]
open(f'{ROOT}/work/pairs_x_{Q}__{M}.txt','w').writelines(f'{Q}_{i:06d} {M}_{j:06d}\n' for i,j in zip(*np.unravel_index(o,S.shape)))
print('sec',round(time.time()-t,1),'top',S.ravel()[o[[0,20,80,179]]],'median',np.median(S))
