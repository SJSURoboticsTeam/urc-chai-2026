"""Mapping + planning in a separate process, so they can never delay the gyro/odometry callbacks."""
import multiprocessing as mp,time,numpy as np,queue
def _put(q,m):
    try: q.put_nowait(m)
    except queue.Full: return False
    return True
def still_good(w,path,pose,free):
    d=np.hypot(*(path-pose[:2]).T); i=int(d.argmin())
    if d[i]>.2: return False,None
    r=path[i:]; c=w.ij(r); return bool(free[c[:,1],c[:,0]].all()),r
def _near(w,p,r=1.2):
    P=w.xy(np.argwhere(w.blocked())[:,::-1]); return P[np.hypot(*(P-p[:2]).T)<r]
def step(w,m,st):
    """m: pose (at the depth image), now (current pose), d (m), K, goal, turning. Keeps the current route unless it is blocked or clearly beaten."""
    if m['turning']: w.near_only(m['d'],m['K'])
    else: w.observe(m['t'],m['pose'],m['d'],m['K'])
    err=''
    if m['goal'] is None: st['path']=None; st['goal']=None
    else:
        if st.get('goal')!=tuple(m['goal']): st['path']=None; st['goal']=tuple(m['goal'])
        free,C,D=w.costmap(m['now']); keep,rest=(False,None) if st['path'] is None else still_good(w,st['path'],m['now'],free)
        if keep and m['t']-st.get('tp',0)<2.: pass
        else:
            P,e=w.plan(m['now'],m['goal']); st['tp']=m['t']; cost=lambda P:C[tuple(w.ij(P)[:,::-1].T)].sum()*.03
            if P is None:
                if not keep: st['path']=None; err=str(e)
            elif not keep or cost(P)<.75*cost(rest): st['switch']=st.get('switch',0)+(st['path'] is not None); st['path']=P
    return dict(t=m['t'],path=st['path'],err=err,clear=w.corridor_clear(),obst=w.xy(np.argwhere(w.blocked()&~w.static)[:,::-1]).round(2),near=_near(w,m['now']),switch=st.get('switch',0))
def _run(grid,Tbc,qi,qo):
    import signal; signal.signal(signal.SIGINT,signal.SIG_IGN); from planner import World
    w=World(np.load(grid),Tbc); st=dict(path=None)
    while True:
        try: m=qi.get(timeout=5)
        except queue.Empty:
            if mp.parent_process() is None or not mp.parent_process().is_alive(): return
            continue
        if m is None: np.savez('/tmp/splat_drive_map.npz',L=w.L,static=w.static); qo.cancel_join_thread(); return
        try: r=step(w,m,st)
        except Exception as e: r=dict(t=m['t'],path=None,err=f'PLANNER {e!r}',clear=False,obst=np.zeros((0,2)),switch=0)
        while not _put(qo,r):
            try: qo.get_nowait()
            except queue.Empty: pass
class Brain:
    def __init__(s,grid,Tbc): c=mp.get_context('fork'); s.qi=c.Queue(1); s.qo=c.Queue(2); s.p=c.Process(target=_run,args=(grid,Tbc,s.qi,s.qo),daemon=True); s.p.start()
    def send(s,m): return _put(s.qi,m)
    def latest(s):
        r=None
        while True:
            try: r=s.qo.get_nowait()
            except queue.Empty: return r
    def close(s):
        try: s.qi.put(None,timeout=1); s.p.join(2)
        except queue.Full: pass
