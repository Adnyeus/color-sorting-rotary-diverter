"""Parse the firmware serial logs into moves (header lines, CSV samples and per-move metrics).

Usage: python parse_logs.py   (prints every forward move found in data/logs)
"""
import re, json, numpy as np
from pathlib import Path
HERE = Path(__file__).resolve().parent
LOGS = HERE.parent / "data" / "logs"
OUT = HERE / "out"
OUT.mkdir(exist_ok=True)
def parse(path, init_prof='quintic', init_T=0.8):
    prof=init_prof; ff=True; vc=0.0; T=init_T
    runs=[]; cur=None; last_det=None
    for ln in open(path):
        ln=ln.strip()
        if not ln: continue
        if ln.startswith('#'):
            m=re.match(r'# profile (\w+)',ln)
            if m: prof=m.group(1)
            if ln.startswith('# feedforward off'): ff=False
            if ln.startswith('# feedforward on'): ff=True
            m=re.match(r'# VC = ([\d.]+)',ln)
            if m: vc=float(m.group(1))
            m=re.match(r'# T = ([\d.]+)',ln)
            if m: T=float(m.group(1))
            m=re.match(r'# detected (\w+) -> bin (\w)',ln)
            if m: last_det=(m.group(1),m.group(2))
            m=re.match(r'# move ([-\d.]+) -> ([-\d.]+) deg\s+(\w+) T=([\d.]+)',ln)
            if m:
                a,b=float(m.group(1)),float(m.group(2))
                cur=dict(start=a,end=b,prof=m.group(3),T=float(m.group(4)),ff=ff,vc=vc,rows=[],fwd=abs(a)<0.5 and abs(b)>0.5,det=last_det)
                runs.append(cur); last_det=None if abs(a)<0.5 and abs(b)>0.5 else last_det
                continue
            m=re.match(r'# end of move: max\|e\| ([-\d.]+) rad\s+e\(T\) ([-\d.]+) rad\s+peak\|u\| ([-\d.]+) V',ln)
            if m and cur: cur.update(maxe=float(m.group(1)),eT=float(m.group(2)),pu=float(m.group(3)))
            m=re.match(r'# after dwell: e ([-\d.]+) rad',ln)
            if m and cur: cur['eD']=float(m.group(1))
            continue
        p=ln.split(',')
        if len(p)==5 and cur is not None:
            try: cur['rows'].append([float(v) for v in p])
            except: pass
    return runs
if __name__=='__main__':
    for f,ip in [(str(LOGS / 'session2_bin_A_profiles_ff.txt'),'quintic'),(str(LOGS / 'session2_bin_C_profiles_ff.txt'),'quintic'),(str(LOGS / 'session1_auto_sort_and_move_time.txt'),'quintic')]:
        R=[r for r in parse(f,ip) if r['fwd']]
        print(f,len(R))
        for r in R: print(' %-9s T=%.1f ff=%d vc=%.1f end=%6.1f maxe=%.4f eT=%.4f eD=%s pu=%.1f det=%s'%(r['prof'],r['T'],r['ff'],r['vc'],r['end'],r.get('maxe',-1),r.get('eT',-1),r.get('eD'),r.get('pu',-1),r['det']))
