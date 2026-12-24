"""Hardware statistics behind Tables 12-14 of the report. Writes out/stats.json.

Usage: python log_stats.py
"""
import json,numpy as np
from parse_logs import parse, LOGS, OUT
A=[r for r in parse(str(LOGS / 'session2_bin_A_profiles_ff.txt')) if r['fwd']]
C=[r for r in parse(str(LOGS / 'session2_bin_C_profiles_ff.txt')) if r['fwd']]
L=[r for r in parse(str(LOGS / 'session1_auto_sort_and_move_time.txt')) if r['fwd']]
binof=lambda r:{-84.4:'A',-44.4:'B',-24.4:'C'}.get(round(r['end'],1))
def st(rs):
    mx=np.array([r['maxe'] for r in rs])*1000; ed=np.array([r['eD'] for r in rs if r.get('eD') is not None])*127; eT=np.array([r['eT'] for r in rs])*1000
    pu=np.array([r['pu'] for r in rs])
    return dict(n=len(rs),mx=(mx.mean(),mx.min(),mx.max()),ed=(ed.mean(),ed.min(),ed.max()),edabs=np.abs(ed).mean(),eT=(eT.mean(),eT.min(),eT.max()),pu=(pu.mean(),pu.max()))
out={}
print('--- Table12 profile/FF (new logs)')
for b,R in [('A',A),('C',C)]:
    for key,f in [('trapezoid',lambda r:r['prof']=='trapezoid'),('cubic',lambda r:r['prof']=='cubic'),('quintic',lambda r:r['prof']=='quintic' and r['ff'] and r['vc']==0),('noFF',lambda r:not r['ff']),('vc',lambda r:r['vc']>0)]:
        s=st([r for r in R if f(r)]); out[f'T12_{b}_{key}']=s
        print(b,key,{k:np.round(v,1) for k,v in s.items()})
print('--- Table13 per bin, quintic T0.8 FF VC0 all logs')
pool=[r for r in L if r['T']==0.8 and binof(r)]+[r for r in A+C if r['prof']=='quintic' and r['ff'] and r['vc']==0]
for b in 'ABC':
    rs=[r for r in pool if binof(r)==b]; s=st(rs); out[f'T13_{b}']=s
    det=sum(1 for r in L if r['det'] and r['det'][1]==b)
    print(b,'det',det,{k:np.round(v,1) for k,v in s.items()})
print('--- Table14 move time')
for b in 'AC':
    for T in (0.2,0.8,2.0,3.0):
        rs=[r for r in L if binof(r)==b and r['T']==T]
        if b=='A' and T==0.8: rs=[r for r in pool if binof(r)=='A']
        if b=='C' and T==0.8: rs=[r for r in pool if binof(r)=='C']
        if not rs: continue
        s=st(rs); out[f'T14_{b}_{T}']=s; print(b,T,{k:np.round(v,1) for k,v in s.items()})
json.dump(out,open(OUT / 'stats.json','w'),default=float)
