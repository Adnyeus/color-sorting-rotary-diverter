"""Figures 5 and 7 of the report: workspace with pads and IK result, and planned trajectories per bin.

Run firmware_sim.py first (it writes out/sim.pkl). Usage: python plot_geometry.py
"""
import pickle,numpy as np,matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import Wedge,FancyBboxPatch,Rectangle
from firmware_sim import OUT, shape,run,HOME,BINS,DELTA,D2R,RP,PV,PAk
plt.rcParams.update({'font.family':'serif','font.serif':['Times New Roman','DejaVu Serif'],'font.size':10,'axes.grid':True,'grid.alpha':.3})
res=pickle.load(open(OUT / 'sim.pkl','rb'))
def get(bn,prof,ff=True,VC=0.0):
    for r in res:
        if r['bin']==bn and r['prof']==prof and r['ff']==ff and r['VC']==VC: return r
F=str(OUT)+'/'
# 1 workspace (firmware angles, top view)
fig,ax=plt.subplots(figsize=(6.2,5.2))
ax.add_patch(Wedge((0,0),134,-90,0,width=26,color='#9ecae1',alpha=.5,label='Paddle sweep (r = 108–134 mm)'))
for a,lab,c in [(-5.65,'Infeed (block at the\npaddle, home 0°)','#888'),(-90,'Bin A (−90°)','#d62728'),(-50,'Bin B (−50°)','#e6b800'),(-30,'Bin C (−30°)','#222')]:
    x,y=RP*np.cos(a*D2R),RP*np.sin(a*D2R)
    ax.add_patch(Rectangle((x-17,y-17),34,34,angle=0,rotation_point='center',fill=False,ec=c,lw=1.8) if False else plt.Polygon([[x+17*(np.cos(a*D2R)*sx-np.sin(a*D2R)*sy),y+17*(np.sin(a*D2R)*sx+np.cos(a*D2R)*sy)] for sx,sy in [(-1,-1),(1,-1),(1,1),(-1,1)]],fill=False,ec=c,lw=1.8))
    ax.text(1.42*x+(30 if a>-10 else 0),1.42*y,lab,ha='center',va='center',fontsize=9,color=c if c!='#e6b800' else '#a07800')
for th,ls in [(0,'-'),(-84.35,'--')]:
    t=th*D2R; ax.plot([-150*np.cos(t),150*np.cos(t)],[-150*np.sin(t),150*np.sin(t)],'k',ls=ls,lw=2.5 if ls=='-' else 1.2,alpha=.8 if ls=='-' else .6,label='Arm at HOME, θ = 0°' if ls=='-' else 'Arm at bin A command, θ* = −84.35°')
ax.plot(0,0,'ko');ax.text(-6,8,'Joint axis',ha='right',fontsize=9)
ax.text(152,6,'x$_0$ (θ = 0)',color='r',fontsize=9)
ax.set_aspect('equal');ax.set_xlim(-80,260);ax.set_ylim(-215,45);ax.set_xlabel('x (mm)');ax.set_ylabel('y (mm)');ax.legend(loc='lower right',fontsize=8)
fig.tight_layout();fig.savefig(F+'workspace.png',dpi=200);plt.close()
# 4 planned trajectories all bins quintic
fig,axs=plt.subplots(1,3,figsize=(7.2,2.5));T=.8;t=np.linspace(0,T,300)
for bn,c in [('A','#d62728'),('B','#e6b800'),('C','#222')]:
    cmd=BINS[bn]*D2R+DELTA;d=cmd-HOME;S=np.array([shape(2,x/T) for x in t])
    axs[0].plot(t,(HOME+d*S[:,0])/D2R,c,label='Bin '+bn);axs[1].plot(t,d*S[:,1]/T,c);axs[2].plot(t,d*S[:,2]/T/T,c)
axs[2].axhline(0.3*9.81/0.127,color='r',ls=':',lw=1);axs[2].axhline(-0.3*9.81/0.127,color='r',ls=':',lw=1);axs[2].text(0.02,21,'slip limit μg/r',fontsize=7,color='r')
for a,tl in zip(axs,['θ (deg)','ω (rad/s)','α (rad/s²)']): a.set_title(tl,fontsize=10);a.set_xlabel('t (s)')
axs[0].legend(fontsize=7);fig.tight_layout();fig.savefig(F+'traj_bins.png',dpi=200);plt.close()
