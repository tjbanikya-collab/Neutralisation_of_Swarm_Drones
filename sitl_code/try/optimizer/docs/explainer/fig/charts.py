import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt, numpy as np
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'axes.spines.top':False,'axes.spines.right':False,
    'axes.edgecolor':'#8a8984','axes.labelcolor':'#52514e','xtick.color':'#52514e','ytick.color':'#52514e',
    'axes.grid':True,'grid.color':'#e6e5e0','grid.linewidth':0.6,'axes.axisbelow':True})
C=['#2a78d6','#eb6834','#1baf7a']; INK='#0b0b0b'; MUTE='#52514e'
def save(fig,name): fig.savefig(name+'.png',dpi=220,bbox_inches='tight'); fig.savefig(name+'.pdf',bbox_inches='tight'); plt.close(fig)

# 1. rework_check small multiples
arms=['baseline','cordon wings','wing blocking']
data={'kills (of 8)':{5:[1,0,2],8:[4,0,4]},'median engage→kill (s)':{5:[32.5,None,16.1],8:[40.7,None,18.7]},
      'enclosed fraction':{5:[0,0,0.17],8:[0,0,0.30]},'trials with swarm contact':{5:[2,0,0],8:[4,1,2]}}
fig,axs=plt.subplots(1,4,figsize=(10,2.8))
x=np.arange(2); w=0.26
for ax,(title,d) in zip(axs,data.items()):
    for j,a in enumerate(arms):
        vals=[d[5][j],d[8][j]]
        for k,v in enumerate(vals):
            if v is None:
                ax.text(x[k]+(j-1)*w,0,'no kill',rotation=90,ha='center',va='bottom',fontsize=7,color=MUTE); continue
            ax.bar(x[k]+(j-1)*w,v,w-0.03,color=C[j],label=a if k==0 else None)
            if v==0: ax.text(x[k]+(j-1)*w,0,'0',ha='center',va='bottom',fontsize=7,color=MUTE)
    ax.set_xticks(x,['N=5','N=8']); ax.set_title(title,fontsize=9,color=INK,loc='left'); ax.grid(axis='x',visible=False)
fig.legend(*axs[0].get_legend_handles_labels(),frameon=False,fontsize=8,loc='lower center',ncol=3,bbox_to_anchor=(0.5,-0.06))
fig.suptitle('Engagement rework check (rework_check, seed 1, 8 bearings per bar group)',x=0.01,ha='left',fontsize=10,color=INK)
fig.tight_layout(); save(fig,'rework')

# 2. validation_v1 baseline vs N
N=[3,4,5,6,8]; cost=[0.613,0.707,0.785,0.636,1.001]; se=[0.062,0.079,0.090,0.060,0.114]; contact=[1,2,3,1,7]; kills=[4,4,3,8,7]
fig,axs=plt.subplots(1,3,figsize=(10,2.6))
axs[0].errorbar(N,cost,yerr=se,color=C[0],marker='o',ms=5,lw=2,capsize=3); axs[0].set_title('mean cost ± SE (lower is better)',loc='left',fontsize=9)
axs[0].set_ylim(0,1.2)
axs[1].bar(N,contact,0.6,color=C[1]); axs[1].set_title('trials with a swarm contact (of 16)',loc='left',fontsize=9)
axs[2].bar(N,kills,0.6,color=C[2]); axs[2].set_title('kills (of 16)',loc='left',fontsize=9)
for ax in axs: ax.set_xticks(N); ax.set_xlabel('swarm size N')
for ax in axs[1:]: ax.grid(axis='x',visible=False)
fig.suptitle('Baseline at production defaults (validation_v1, 80 trials) — what the optimizer must beat',x=0.01,ha='left',fontsize=10,color=INK)
fig.tight_layout(); save(fig,'baseline')

# 3. evaluation set map
fig,ax=plt.subplots(figsize=(4.6,4.6)); ax.set_aspect('equal'); ax.grid(False)
for s in ['left','bottom']: ax.spines[s].set_visible(False)
ax.set_xticks([]); ax.set_yticks([])
th=np.linspace(0,2*np.pi,200); ax.plot(110*np.sin(th),110*np.cos(th),color='#d6d5cf',lw=1)
ax.plot(100*np.sin(th),100*np.cos(th),color='#d6d5cf',lw=0.8,ls=':')
ax.text(0,-100+4,'sensor range 100 m',ha='center',fontsize=7,color=MUTE)
kinds={0:2,90:2,180:2,270:2,45:3,225:3,135:4,315:4}; col={2:C[0],3:C[1],4:C[2]}
for b,k in kinds.items():
    r=np.radians(b); x,y=110*np.sin(r),110*np.cos(r)
    ax.plot([x],[y],'o',ms=11,color=col[k],mec='white',mew=2)
    ax.text(1.2*x,1.2*y,f'{b}°\ngo{k}',ha='center',va='center',fontsize=7.5,color=INK)
    ax.annotate('',xy=(0.2*x,0.2*y),xytext=(0.9*x,0.9*y),arrowprops=dict(arrowstyle='->',color='#c3c2b7',lw=0.8))
ax.plot([0],[0],'s',ms=9,color=MUTE); ax.text(0,-12,'swarm spawn\n(patrol start)',ha='center',va='top',fontsize=7,color=MUTE)
from matplotlib.lines import Line2D
ax.legend([Line2D([],[],marker='o',ls='',color=col[k],ms=8) for k in (2,3,4)],
          ['go2 original (×4)','go3 flee-nearest (×2)','go4 lure & juke (×2)'],frameon=False,fontsize=7.5,loc='lower center',bbox_to_anchor=(0.5,-0.13),ncol=3)
ax.set_xlim(-150,150); ax.set_ylim(-150,150)
ax.set_title('Evaluation set: 8 trials per candidate (seed 1)',fontsize=9.5,color=INK)
save(fig,'evalset')
