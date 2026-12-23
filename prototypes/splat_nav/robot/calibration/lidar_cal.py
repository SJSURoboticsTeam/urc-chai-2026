import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
import sys; from common import *; import json; import vps_client as v; from core import *; from lidar_loc import *; from ground_pose import *; from scipy.optimize import least_squares; from scipy.spatial import cKDTree; from scipy.spatial.transform import Rotation as Ro
f=lambda n,pr=None:v.fix(*[np.load(S+n)[k] for k in('im','z','K')],pr); pA,sA,_=f('grab2.npz'); pB,sB,_=f('grab4.npz'); pC,sC,_=f('grab5.npz'); 
if pC is None: pC,sC,_=f('grab5.npz',np.array([-1.368,-.429,1.069])); 
pD,sD,_=f('grab6.npz'); print('D',pD,sD); print('A',pA,sA,'\nB',pB,sB,'\nC',pC,sC)
L=json.load(open(S+'leg.json')); z=np.load(S+'scans_leg.npz'); o=np.r_[0,np.cumsum(z['n'])]; t=z['t']; print('scan clock',t[0],t[-1],'leg clock',L[0]['ros'],L[-1]['ros'])
mv=[q['ros'] for q in L if q['cmd']!=[0,0]]; g=lambda i:z['P'][o[i]:o[i+1],:3]; a=[g(i) for i in range(len(t)) if t[i]<mv[0]-.3]; b=[g(i) for i in range(len(t)) if t[i]>mv[-1]+2.]; c=np.load(S+'scans_C.npz')['P'][:,:3]; d4=np.load(S+'scans_D.npz')['P'][:,:3]
def prep(P): P=np.asarray(P,float); r=np.linalg.norm(P,axis=1); P=P[(r>.35)&(r<7)]; r=np.random.default_rng(0); P=P[r.permutation(len(P))[:120000]]; return voxel(P,.06)
Q=[prep(np.concatenate(k)) for k in(a,b) if len(k)]+[prep(c),prep(d4)]; print('scans at A,B:',len(a),len(b),'voxels',[len(q) for q in Q]); PB=[p for p,k in((pA,a),(pB,b)) if len(k)]+[pC,pD]
bz=np.load(f'{ROOT}/atlas/living_room.npz'); M=LidarMap(bz['cloud'].astype(float)@G_M[:3,:3].T-[0,0,float(bz['floor_y'])]); T0=np.load(S+'Tbl.npy')
np.savez(S+'cal_in.npz',PB=np.array(PB),T0=T0,**{f'Q{i}':q for i,q in enumerate(Q)})
sg=np.array([.02,.02,.01]); free=[np.array([.02,.02,.01])]*len(PB)
def solve_cal(idx,bias,scale,start):
    n=len(idx); x=np.zeros(8+3*n); x[:3]=Ro.from_matrix(T0[:3,:3]).as_rotvec(); x[3:6]=start
    def W(x,k,i):
        q=Q[i]; r=np.linalg.norm(q,axis=1,keepdims=True); p=q*(1+x[7]*scale)+q/r*x[6]*bias; p=p@Ro.from_rotvec(x[:3]).as_matrix().T+x[3:6]; e=PB[i]+x[8+3*k:11+3*k]; cs,sn=np.cos(e[2]),np.sin(e[2]); return p@np.array([[cs,-sn,0],[sn,cs,0],[0,0,1]]).T+[e[0],e[1],0]
    for th in(.6,.4,.3,.2,.15,.1,.1,.1):
        C=[]
        for k,i in enumerate(idx): d,j=M.t.query(W(x,k,i)); m=(d<th)&M.ok[np.minimum(j,len(M.ok)-1)]; C.append((m,j[m]))
        def F(x): return np.concatenate([np.concatenate([((W(x,k,i)[m]-M.P[j])*M.N[j]).sum(1)/.03/np.sqrt(len(j))*30 for k,(i,(m,j)) in enumerate(zip(idx,C))]),np.concatenate([x[8+3*k:11+3*k]/free[i] for k,i in enumerate(idx)]),(x[6:8]/[.3,.05])])
        x=least_squares(F,x,loss='soft_l1',max_nfev=15).x
    fit=[float(np.mean(M.t.query(W(x,k,i))[0]<.05)) for k,i in enumerate(idx)]; return x,fit
if __name__=='__main__':
    for bias,scale in((0,0),(1,0),(0,1),(1,1)):
        x,fit=solve_cal(range(len(Q)),bias,scale,T0[:3,3]); print('ALL bias %.3f scale %+.4f mount xyz'%(x[6]*bias,x[7]*scale),x[3:6].round(3),'rpy',Ro.from_rotvec(x[:3]).as_euler('xyz',degrees=True).round(1),'within5cm',np.round(fit,2),'pose shifts cm/deg',[(100*x[8+3*k:10+3*k]).round(1).tolist()+[round(float(np.degrees(x[10+3*k])),1)] for k in range(len(Q))],flush=True)
