# robust rigid day->night alignment from LiDAR-lifted matches
from common import *
def umeyama(A,B):
    a,b=A.mean(0),B.mean(0);U,_,V=np.linalg.svd((B-b).T@(A-a));D=np.diag([1,1,np.sign(np.linalg.det(U@V))]);R=U@D@V;T=np.eye(4);T[:3,:3]=R;T[:3,3]=b-R@a;return T
def corr(M,FA,FB,kpc={}):
    P,Q,I=[],[],[]
    for k in M.files:
        a,b=k.split('|');m=M[k]
        if len(m)<12: continue
        fa,fb=FA[int(a[-6:])],FB[int(b[-6:])]
        for n in(a,b):
            if n not in kpc: kpc[n]=np.load(f'{ROOT}/work/feat/{n}.npz')['kp']
        X=lift(fa,kpc[a][m[:,0]]);Y=lift(fb,kpc[b][m[:,1]]);ok=np.isfinite(X[:,0])&np.isfinite(Y[:,0])
        P.append(X[ok]@fa['c2w'][:3,:3].T+fa['c2w'][:3,3]);Q.append(Y[ok]@fb['c2w'][:3,:3].T+fb['c2w'][:3,3]);I+=[k]*ok.sum()
    return np.concatenate(P),np.concatenate(Q),np.array(I)
def ransac(P,Q,th=.15,n=4000,seed=0):
    r=np.random.default_rng(seed);best=0;T=None
    for _ in range(n):
        i=r.choice(len(P),3,replace=False);t=umeyama(P[i],Q[i]);c=(np.linalg.norm(P@t[:3,:3].T+t[:3,3]-Q,axis=1)<th).sum()
        if c>best:best,T=c,t
    for _ in range(10):
        e=np.linalg.norm(P@T[:3,:3].T+T[:3,3]-Q,axis=1);T=umeyama(P[e<th],Q[e<th])
    return T,e
if __name__=='__main__':
    P,Q,I=corr(np.load(f'{ROOT}/work/m_cross0_0.npz'),load(DAY),load(NIGHT));T,e=ransac(P,Q)
    print('corr',len(P),'inl<15cm',(e<.15).mean().round(3),(e<.15).sum(),'median inl err',np.median(e[e<.15]).round(4),'pairs',len(set(I[e<.15])))
    print(T.round(4),'\ntilt deg',np.degrees(np.arccos(T[1,1])).round(3));np.save(f'{ROOT}/work/T_night_day_raw.npy',T)
