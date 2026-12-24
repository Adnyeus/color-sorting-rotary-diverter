"""Figure 14 of the report: logged hardware tracking for bin A with and without feedforward.

Usage: python plot_hardware.py   (writes out/hw_binA_ff.png)
"""
import numpy as np,matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
from parse_logs import parse, LOGS, OUT
plt.rcParams.update({'font.family':'serif','font.serif':['Times New Roman','DejaVu Serif'],'font.size':10,'axes.grid':True,'grid.alpha':.3})
D=180/np.pi
A=[r for r in parse(str(LOGS / 'session2_bin_A_profiles_ff.txt')) if r['fwd'] and r['prof']=='quintic']
groups=[('No feedforward',[r for r in A if not r['ff']],'C0'),('FF, V$_C$ = 0',[r for r in A if r['ff'] and r['vc']==0],'C1'),('FF, V$_C$ = 1.3 V',[r for r in A if r['vc']>0],'C2')]
fig,axs=plt.subplots(3,1,figsize=(6.6,6.2),sharex=True)
for nm,rs,c in groups:
    for k,r in enumerate(rs):
        L=np.array(r['rows']); L=L[L[:,0]<=1100]; t=L[:,0]/1000
        lab=nm if k==0 else None
        axs[0].plot(t,L[:,2]*D,color=c,lw=1,alpha=.85,label=lab)
        axs[1].plot(t,(L[:,1]-L[:,2])*1000,color=c,lw=1,alpha=.85,label=lab)
        axs[2].plot(t,L[:,3],color=c,lw=1,alpha=.85,label=lab)
axs[0].plot(t,L[:,1]*D,'k--',lw=.9,label='Reference')
for a in axs: a.axvline(0.8,color='grey',ls=':',lw=.8)
axs[1].text(0.81,axs[1].get_ylim()[1]*0.85 if False else 150,'end of move',fontsize=8,color='grey')
axs[0].set_ylabel('θ (deg)');axs[1].set_ylabel('e = θ$_r$ − θ (mrad)');axs[2].set_ylabel('u (V)');axs[2].set_xlabel('t (s)')
axs[0].legend(fontsize=8,loc='upper right');axs[1].legend(fontsize=8,loc='lower left')
axs[0].set_title('Hardware, bin A, quintic, T = 0.8 s (three runs per setting, 0.3 s dwell)',fontsize=10)
fig.tight_layout();fig.savefig(OUT / 'hw_binA_ff.png',dpi=200);plt.close()
