import os,sys; os.environ['PYTORCH_ENABLE_MPS_FALLBACK']='1'
import torch,numpy as np,cv2,time
from common import *
from lightglue import ALIKED
dev='mps'; ex=ALIKED(max_num_keypoints=3072,detection_threshold=0.005).eval().to(dev)
os.makedirs(f'{ROOT}/work/feat',exist_ok=True); t=time.time()
for s in sys.argv[1:]:
    for f in load(s):
        o=f"{ROOT}/work/feat/{s}_{f['index']:06d}.npz"
        if os.path.exists(o): continue
        im=cv2.imread(f"{ROOT}/data/{s}/{f['image']}")[:,:,::-1]; W,H=f['width'],f['height']
        im=cv2.resize(im,(W*2//5,H*2//5),interpolation=cv2.INTER_AREA); k=upright_k(f['c2w'])
        r=np.rot90(im,k).copy(); x=torch.from_numpy(r).permute(2,0,1)[None].float().to(dev)/255
        with torch.no_grad(): q=ex({'image':x})
        kp=q['keypoints'][0].cpu().numpy()
        np.savez(o,kr=kp,size=np.array([r.shape[1],r.shape[0]]),desc=q['descriptors'][0].cpu().numpy(),kp=rot_pts_back(kp+.5,k,im.shape[1],im.shape[0])*2.5)
        if f['index']%20==0: print(s,f['index'],len(kp),k,round(time.time()-t,1),flush=True)
