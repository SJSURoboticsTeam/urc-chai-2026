"""Held-out view quality (every 8th training-order frame, as Brush splits): PSNR/SSIM + depth error vs LiDAR (conf 2)."""
import sys; from render import *; from common import *; from dataset import refined
from scipy.ndimage import gaussian_filter as gf
def ssim(a,b):
    a,b=a.mean(2),b.mean(2); m=lambda x:gf(x,1.5); u,v=m(a),m(b); c=m(a*b)-u*v; return (((2*u*v+1e-4)*(2*c+9e-4))/((u*u+v*v+1e-4)*(m(a*a)-u*u+m(b*b)-v*v+9e-4))).mean()
def ev(s,ply,sel=None,save=None,W=960):
    F=[f for f in refined(s)[0] if f['obs']>=30]; F=F[::8] if sel is None else sel; G=load_ply(ply); H=W*9//16; k=W/3840; R=[]; tiles=[]
    for f in F:
        im,A,D=render(G,f['c2w'],f['fx']*k,f['fx']*k,W/2,H/2,W,H); g=cv2.resize(cv2.imread(f"{ROOT}/work/und_{s}/{f['index']:06d}.jpg")[:,:,::-1],(W,H),interpolation=cv2.INTER_AREA)/255.
        d,c=depth(f); v,u=np.mgrid[4:140:3,4:252:3]; px=np.stack([(u.ravel()+.5)*15,(v.ravel()+.5)*15],1); X=lift(f,px,(d,c)); n=cv2.undistortPoints(px[:,None],f['K'],f['dist'])[:,0]*f['fx']*k+[W/2,H/2]; o=np.isfinite(X[:,2])&(n>0).all(1)&(n[:,0]<W)&(n[:,1]<H); n=n[o].astype(int); z=X[o,2]; r=D[n[:,1],n[:,0]]; e=np.where(r>0,abs(r-z),9.); cov=A>.9
        R.append([f['index'],-10*np.log10(((im-g)**2).mean()),ssim(im,g),np.median(e)*100 if len(e) else np.nan,(e<.05).mean() if len(e) else np.nan,cov.mean()])
        if save: tiles.append(np.hstack([cv2.resize((x*255).astype(np.uint8),(480,270)) for x in (g[:,:,::-1],im[:,:,::-1])]+[cv2.resize(cv2.applyColorMap((np.clip(D/4,0,1)*255).astype(np.uint8),cv2.COLORMAP_TURBO),(480,270))]))
    if save: cv2.imwrite(save,np.vstack(tiles[:9]))
    R=np.array(R); print(f"{ply.split('/')[-2]}: {len(G['X'])/1e3:.0f}k splats | held-out n={len(R)} PSNR {R[:,1].mean():.2f} SSIM {R[:,2].mean():.3f} | depth err med {np.nanmedian(R[:,3]):.1f}cm, within 5cm {np.nanmean(R[:,4]):.0%} | covered {R[:,5].mean():.0%}"); return R
if __name__=='__main__': print(ev(sys.argv[1],sys.argv[2],save=sys.argv[3] if len(sys.argv)>3 else None).round(2))
