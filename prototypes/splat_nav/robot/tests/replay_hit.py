"""Replays the logged 2026-12-22 can strike: would the footprint check have stepped in, given the can's true position?"""
import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
import json,numpy as np; from safety import *
L=[q for q in json.load(open(S+'full1.json'))['log'] if q['pose']]; C=np.array([[-2.08,.39],[-2.04,.58],[-1.98,.8],[-1.87,.85],[-1.63,.85],[-1.58,1.36],[-1.36,1.38]]); th=np.linspace(0,6.28,16); P=np.concatenate([c+.033*np.stack([np.cos(th),np.sin(th)],1) for c in C]); sent=[(0.,0.)]*3; first=None
for q in L:
    if 24<q['T']<34:
        u,g,ch=safe(np.array(q['pose']),tuple(q['cmd']),sent,P)
        if ch and first is None: first=q['T']
        if int(round(q['T']*10))%5==0 or (ch and q['T']==first): print(q['T'],q['pose'],'body gap now %.1f cm'%(100*gap(q['pose'],P)),'sent',q['cmd'],'-> check gives',tuple(np.round(u,2)),'predicted gap %.1f'%(100*g))
    sent=sent[1:]+[tuple(q['cmd'])]
print('check first intervenes at T =',first)
