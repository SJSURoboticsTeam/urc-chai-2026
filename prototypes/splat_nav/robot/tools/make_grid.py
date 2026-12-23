import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
import sys; from core import *; from common import *; from scipy.ndimage import binary_closing,label,binary_opening
z=np.load(f'{ROOT}/atlas/{sys.argv[1]}.npz'); W=(G_M[:3,:3]@z['cloud'].astype(float).T).T; h=W[:,2]-float(z['floor_y']); rs=.04; lo=W[:,:2].min(0)-.2; n=((W[:,:2].max(0)+.2-lo)/rs).astype(int)
def cnt(m): A=np.zeros((n[1],n[0]),int); i=((W[m,:2]-lo)/rs).astype(int); np.add.at(A,(i[:,1],i[:,0]),1); return A
st=cnt((h>.06)&(h<.32))>=3; fl=binary_closing(cnt(abs(h)<.05)>=1,np.ones((3,3)),2)|st; np.savez(f'{ROOT}/atlas/{sys.argv[1]}_grid.npz',lo=lo,rs=rs,static=st,floor=fl); print('grid',n,'floor m2',round(fl.sum()*rs*rs,1),'obstacle cells',st.sum())
