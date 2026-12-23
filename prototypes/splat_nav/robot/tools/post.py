import os,sys; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from paths import *
import json,sys,collections,numpy as np; L=json.load(open(sys.argv[1]));  L=L['log'] if isinstance(L,dict) else L; print(collections.Counter((q['state'],q['why']) for q in L)); st=[i for i,q in enumerate(L) if q['state'] not in('INIT',)]
for q in L[st[0]::max(1,len(L[st[0]:])//int(sys.argv[2]))]: print(q['T'],q['state'],q['cmd'],q['pose'],'sig',q['sig_cm'],'obst',q['new_obst'],'left',q['left'],'sw',q['switch'],'body',q.get('body_cm'),'slip',q['slip'],'L',q['lfit'],q['nlid'],q['why'][:30],'|',q['vps'][:44])
P=np.array([q['pose'] for q in L[st[0]:]]); print('net move',np.hypot(*(P[-1]-P[0])[:2]).round(3),'path len',np.hypot(*np.diff(P[:,:2],axis=0).T).sum().round(2),'commanded',round(sum(q['cmd'][0] for q in L)*.1,2),'max gap',max(q['gap'] for q in L),'closest body gap seen',min(q.get('body_cm',999) for q in L),'reinit',L[-1]['reinit'],'T',L[-1]['T'])
