import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
from core import *; from common import *; from lidar_loc import *; from scipy.spatial.transform import Rotation as Ro
q=np.load(S+'scan.npz'); P=q['P'].astype(float); r=np.linalg.norm(P,axis=1); P=P[(r>.25)&(r<8)]; t=q['T']; U=np.eye(4); U[:3,:3]=Ro.from_quat(t[3:]).as_matrix(); U[:3,3]=t[:3]
b=np.load(f'{ROOT}/atlas/living_room.npz'); fy=float(b['floor_y']); C=b['cloud'].astype(float)@G_M[:3,:3].T-[0,0,fy]; M=LidarMap(C); cam=np.array([-1.2400944808996475, -0.7007635070289238, 2.090527740595777])
def B(p,z=0): c,s=np.cos(p[2]),np.sin(p[2]); T=np.eye(4); T[:2,:2]=[[c,-s],[s,c]]; T[:3,3]=[p[0],p[1],z]; return T
g=q['g']/np.linalg.norm(q['g']); print('points',len(P),'gravity in base via URDF (want 0,0,1):',(U[:3,:3]@g).round(3))
W=P@U[:3,:3].T+U[:3,3]; near=(np.hypot(W[:,0],W[:,1])<2)&(abs(W[:,2])<.15); print('lowest points in base z pct1/5:',np.percentile(W[near,2],[1,5,50]).round(3) if near.any() else None)
np.random.default_rng(0).shuffle(P); P=P[:60000]
for name,off in (('from camera pose',[0,0,0]),('+20cm x',[.2,0,0]),('-20cm y',[0,-.2,0]),('+10deg',[0,0,.17]),('-10deg,15cm',[.1,.1,-.17])):
    T,fr,rms,H=M.icp(P,B(cam+off)@U); Tb=T@np.linalg.inv(U); e=np.degrees(np.arccos(np.clip(Tb[2,2],-1,1))); y=np.arctan2(Tb[1,0],Tb[0,0]); print(f'{name:18s} fit {fr:.2f} rms {rms*100:.1f}cm  L2-minus-camera: dx {100*(Tb[0,3]-cam[0]):+.1f} dy {100*(Tb[1,3]-cam[1]):+.1f}cm dyaw {np.degrees((y-cam[2]+np.pi)%(2*np.pi)-np.pi):+.1f}deg  base height {Tb[2,3]*100:+.1f}cm tilt {e:.1f}deg')
T,_,_,_=M.icp(P,B(cam)@U); Tbl=np.linalg.inv(B(cam))@T; print('mount from map: xyz',Tbl[:3,3].round(3),'URDF',U[:3,3].round(3),'rot diff deg',np.degrees(np.linalg.norm(Ro.from_matrix(Tbl[:3,:3].T@U[:3,:3]).as_rotvec())).round(1)); np.save(S+'Tbl.npy',Tbl)
