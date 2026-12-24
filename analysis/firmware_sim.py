"""Python model of the complete firmware loop (Section 10.1 of the report).

Runs every bin/profile/feedforward case, prints the forward-move metrics and saves out/sim.pkl.
Usage: python firmware_sim.py
"""
import numpy as np, json
from pathlib import Path
HERE = Path(__file__).resolve().parent
LOGS = HERE.parent / "data" / "logs"
OUT = HERE / "out"
OUT.mkdir(exist_ok=True)
D2R=np.pi/180
# identified plant (plant_identified.mat)
J=0.0030; b=0.0074; K1=0.0242; Tc=0.0315
# firmware constants
Kp,Ki,Kd,Tf=15.08,25.0,2.05,0.030; VSAT=12.0; PK,PA=8.009,2.4465; CPR=896.2; Ts=0.002
HOME=0.0; BINS={'A':-90.0,'B':-50.0,'C':-30.0}; RP=127.0; BLK=22.0; BT=3.0
DELTA=np.arcsin((BLK/2+BT/2)/RP)
PV={0:1.5,1:1.5,2:1.875}; PAk={0:4.5,1:6.0,2:5.7735}; NAMES=['trapezoid','cubic','quintic']
def shape(k,u):
    if u<=0: return 0,0,0
    if u>=1: return 1,0,0
    if k==0:
        if u<1/3: return 2.25*u*u,4.5*u,4.5
        if u<2/3: return .25+1.5*(u-1/3),1.5,0
        w=1-u; return 1-2.25*w*w,4.5*w,-4.5
    if k==1: return u*u*(3-2*u),6*u*(1-u),6-12*u
    return u**3*(10+u*(-15+6*u)),30*u*u*(1-u)**2,60*u*(1-u)*(1-2*u)
def run(binname,k=2,T=0.8,ff=True,VC=0.0,dwell=0.3,mu=0.3):
    cmd=BINS[binname]*D2R+DELTA   # sweep towards negative angles: paddle stops delta short of the pad
    t0=0.2; tend=t0+2*T+dwell+0.3
    dt=1e-4; n=int(tend/dt); ks=int(Ts/dt)
    x=HOME; w=0.0; I=0; Dt=0; ep=0; u=0; ffv=0
    log=[]; maxe=0; peaku=0; eT=None; eD=None
    for i in range(n):
        t=i*dt
        if i%ks==0:
            # reference
            if t<t0: r=(HOME,0,0)
            elif t<t0+T:
                s,sd,sdd=shape(k,(t-t0)/T); d=cmd-HOME; r=(HOME+d*s,d*sd/T,d*sdd/T/T)
            elif t<t0+T+dwell: r=(cmd,0,0)
            elif t<t0+2*T+dwell:
                s,sd,sdd=shape(k,(t-t0-T-dwell)/T); d=cmd-HOME; r=(cmd-d*s,-d*sd/T,-d*sdd/T/T)
            else: r=(HOME,0,0)
            y=np.round(x*CPR/(2*np.pi))*2*np.pi/CPR
            e=r[0]-y
            Dt=(Tf*Dt+Kd*(e-ep))/(Tf+Ts); ep=e
            ffv=0
            if ff:
                ffv=(r[2]+PA*r[1])/PK
                if r[1]>0.02: ffv+=VC
                elif r[1]<-0.02: ffv-=VC
            v=ffv+Kp*e+I+Dt; u=min(VSAT,max(-VSAT,v)); sat=v!=u
            if not(sat and v*e>0): I+=Ki*e*Ts
            if t0<=t<t0+T: maxe=max(maxe,abs(e)); peaku=max(peaku,abs(u))
            if eT is None and t>=t0+T: eT=e
            if eD is None and t>=t0+T+dwell: eD=e
            log.append((t,r[0],y,u,ffv,r[1],r[2]))
        tq=K1*u-b*w
        if w==0 and abs(tq)<=Tc: tq=0
        else:
            sg=np.sign(w) if w!=0 else np.sign(tq); tq-=Tc*sg
        wn=w+tq/J*dt
        if w!=0 and np.sign(wn)!=np.sign(w): wn=0
        w=wn; x+=w*dt
    L=np.array(log)
    return dict(bin=binname,prof=NAMES[k],T=T,ff=ff,VC=VC,cmd_deg=cmd/D2R,maxe=maxe,eT=eT,eD=eD,peaku=peaku,
                dth=abs(cmd-HOME)/D2R,pkw=PV[k]*abs(cmd-HOME)/T,pka=PAk[k]*abs(cmd-HOME)/T/T,log=L)
if __name__=='__main__':
    res=[]
    for bn in 'ABC':
        for k in range(3): res.append(run(bn,k))
    for bn in 'ABC':
        res.append(run(bn,2,ff=False)); res.append(run(bn,0,ff=False))
        for k in range(3): res.append(run(bn,k,VC=1.3))
    import pickle; pickle.dump(res,open(OUT / 'sim.pkl','wb'))
    for r in res: print(r['bin'],r['prof'],r['T'],'FF' if r['ff'] else 'noFF',r['VC'],'cmd %.2f maxe %.4f eT %.4f eD %.4f pu %.2f pkw %.2f pka %.1f '%(r['cmd_deg'],r['maxe'],r['eT'],r['eD'],r['peaku'],r['pkw'],r['pka']))
