import os,sys,time,torch,numpy as np
os.environ['PYTORCH_ENABLE_MPS_FALLBACK']='1'
from common import *; from lightglue import LightGlue
pairs=[l.split() for l in open(sys.argv[1])][int(os.environ.get('SH',0))::int(os.environ.get('NS',1))]; out=sys.argv[2]
m=LightGlue(features='aliked',depth_confidence=-1,width_confidence=-1).eval().to('mps').half(); C={}
def ft(n):
    if n not in C:
        z=np.load(f'{ROOT}/work/feat/{n}.npz'); C[n]=(torch.from_numpy(z['kr'])[None].half().to('mps'),torch.from_numpy(z['desc'])[None].half().to('mps'),torch.tensor(z['size'])[None].half().to('mps'))
    return C[n]
R={};t=time.time()
for n,(a,b) in enumerate(pairs):
    A,B=ft(a),ft(b)
    with torch.no_grad(): r=m({'image0':dict(keypoints=A[0],descriptors=A[1],image_size=A[2]),'image1':dict(keypoints=B[0],descriptors=B[1],image_size=B[2])})
    m0=r['matches0'][0].cpu().numpy(); s=r['matching_scores0'][0].float().cpu().numpy(); i=np.where((m0>-1)&(s>.2))[0]
    R[f'{a}|{b}']=np.stack([i,m0[i]],1).astype(np.int32)
    if n in(10,50) or n%200==199: print(n,len(pairs),round(time.time()-t,1),flush=True)
np.savez(f"{out}_{os.environ.get('SH',0)}.npz",**R); print('done',len(R),round(time.time()-t,1))
