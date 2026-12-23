import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
from core import *; from localize import *; from ground_pose import *; from scipy.spatial import cKDTree
g=np.load(S+'grab.npz'); z=g['z']/1000.; K=g['K']; b=f'{ROOT}/atlas/living_room.npz'; fy=float(np.load(b)['floor_y'])
h,pi,ro,n=fit_mount(z,K); print('floor fit: camera height %.3f m, pitch(down) %.2f deg, roll %.2f deg, pts %d'%(h,np.degrees(pi),np.degrees(ro),n))
m=Map.load(b); L=Localizer(m); q=L.net.extract(g['im']); uv,X=[],[]
for j in m.retrieve(q,10):
    k=m.kf[j]; a,c=L.net.match(q,k); o=np.isfinite(k['X'][c,0]); uv.append(q['kp'][a[o]]); X.append(k['X'][c[o]])
uv,X=np.concatenate(uv),np.concatenate(X); Xg=X@G_M[:3,:3].T-[0,0,fy]; zd=zat(z.astype(np.float32),uv,1); p0=np.load(S+'grid_meta.npz')['p']; C=m.cloud.astype(float)@G_M[:3,:3].T-[0,0,fy]; t=cKDTree(C); Kd=z>0
def geo(p,Tbc,hi=5.):
    v,u=np.mgrid[4:480:8,4:640:8]; d=z[v,u]; k=(d>.6)&(d<hi); P=np.stack([(u[k]-K[0,2])/K[0,0]*d[k],(v[k]-K[1,2])/K[1,1]*d[k],d[k]],1)@Tbc[:3,:3].T+Tbc[:3,3]; c,s=np.cos(p[2]),np.sin(p[2]); W=P@np.array([[c,-s,0],[s,c,0],[0,0,1]]).T+[p[0],p[1],0]; e=t.query(W)[0]; f=d[k]>2; return np.median(e[f]),np.mean(e[f]<.12),np.median(W[(d[k]<1.2)&(abs(P[:,2])<.1),2]) if ((d[k]<1.2)&(abs(P[:,2])<.1)).any() else np.nan
print('matches',len(uv),'old pose',p0.round(3))
for name,T in(('URDF 0.207',mount(.2071)),('measured, level',mount(.105)),('measured+floor fit',mount(.105,pi,ro))):
    for dn,zz in(('visual+depth',zd),('visual only',np.full(len(uv),np.nan))):
        p,cov,ok,e,dz,bz=solve(uv,Xg,zz,K,T,p0); print(f'{name:20s} {dn:13s} pose',p.round(3),'sigma cm',(np.sqrt(np.diag(cov))[:2]*100).round(1),'inl',ok.sum(),'reproj %.2fpx'%e,'depth |res| %.3f bias %+.3f'%(dz,bz),'far depth-to-map median %.3f within12cm %.2f floor z %.3f'%geo(p,T))
print('--- stereo offset'); T=mount(.105,pi,ro); p,cov,ok,e,_,_=solve(uv,Xg,np.full(len(uv),np.nan),K,T,p0); c,s=np.cos(p[2]),np.sin(p[2]); R=np.array([[c,-s,0],[s,c,0],[0,0,1]]); zt=(((Xg-[p[0],p[1],0])@R-T[:3,3])@T[:3,:3])[:,2]; k=ok&np.isfinite(zd)
i=1/zd[k]-1/zt[k]; off=np.median(i); print('disparity offset 1/m median %.4f MAD %.4f n %d'%(off,np.median(abs(i-off)),k.sum()),'by range',[(a,round(float(np.median(i[(zt[k]>=a)&(zt[k]<a+1)])),4),int(((zt[k]>=a)&(zt[k]<a+1)).sum())) for a in(2,3,4,5) if ((zt[k]>=a)&(zt[k]<a+1)).sum()>5])
zc=np.where(z>0,1/np.maximum(1/np.maximum(z,1e-3)-off,.1),0); z=zc
zd2=zat(zc.astype(np.float32),uv,1); p2,cov,ok,e,dz,bz=solve(uv,Xg,zd2,K,T,p0); print('corrected depth: pose',p2.round(3),'inl',ok.sum(),'reproj %.2f depth |res| %.3f bias %+.3f'%(e,dz,bz),'far depth-to-map median %.3f within12cm %.2f floor z %.3f'%geo(p2,T))
# independent pose test: depth-only alignment to the map from deliberately wrong starts
v,u=np.mgrid[4:240:6,4:640:6]; d=zc[v,u]; o=(d>1.8)&(d<5.5); P=np.stack([(u[o]-K[0,2])/K[0,0]*d[o],(v[o]-K[1,2])/K[1,1]*d[o],d[o]],1)@T[:3,:3].T+T[:3,3]
from lidar_loc import normals; N,_=normals(C,t)
for st in([0,0,0],[.25,0,.05],[-.25,.1,-.05],[0,-.25,.05]):
    x=p2+st
    for th in(.6,.5,.4,.3,.25,.2,.2,.2,.2,.2):
        c,s=np.cos(x[2]),np.sin(x[2]); W=P@np.array([[c,-s,0],[s,c,0],[0,0,1]]).T+[x[0],x[1],0]; dd,j=t.query(W); a=dd<th; n=N[j[a]]; r=((W[a]-C[j[a]])*n).sum(1); w=1/(1+(r/.05)**2); l=W[a]-[x[0],x[1],0]; J=np.c_[n[:,0],n[:,1],-l[:,1]*n[:,0]+l[:,0]*n[:,1]]; x=x-np.linalg.solve(J.T@(J*w[:,None])+np.eye(3)*1e-6,J.T@(w*r))
    print('depth-only from',st,'-> differs from visual pose by cm',((x-p2)[:2]*100).round(1),'deg',np.degrees(x[2]-p2[2]).round(2),'fit median %.3f'%np.median(dd))
np.savez(CAL+'calib.npz',pitch=pi,roll=ro,h=.105,disp=off)
