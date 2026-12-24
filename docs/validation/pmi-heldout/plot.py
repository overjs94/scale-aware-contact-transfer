"""Rebuild the paired comparison from the compact CSV with Matplotlib."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator

root=Path(__file__).resolve().parent
with (root/'trials/outcomes.csv').open() as f:
    rows=list(csv.DictReader(f))
plants={'reference':'2.0 kg    μ = 0.80','mass':'2.2 kg    μ = 0.80',
        'friction':'2.0 kg    μ = 0.68','both':'2.2 kg    μ = 0.68'}
conditions={'baseline':'No pulse','early':'Early','late':'Late'}
colors={'on':'#006f73','off':'#b14b18'}
markers={'ipopt':'o','ci-ddp-merit':'D'}
index={(r['plant'],r['condition'],r['source_margin'],r['solver']):r for r in rows}
if len(rows)!=48 or len(index)!=48:
    raise ValueError('Expected 48 unique paired records')

ink='#16293b'
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'text.color':ink,
                     'axes.labelcolor':ink,'xtick.color':ink,'ytick.color':ink})
fig,axes=plt.subplots(1,2,figsize=(11.3,6.8),gridspec_kw={'wspace':.09})
fig.subplots_adjust(left=.27,right=.975,bottom=.15,top=.77)
fig.text(.035,.925,'Source wrench margin and measured contact',fontsize=19,weight='bold')
fig.text(.035,.88,'Docked RBY1 + RB5-850E    /    48 MuJoCo runs    /    One fixed controller',fontsize=11)
handles=[Line2D([],[],color=colors[k],lw=3,label='Margin '+k) for k in colors]
handles+=[Line2D([],[],marker=markers[m],color=ink,lw=0,markersize=5,label=label)
          for m,label in zip(markers,('IPOPT','CI-DDP'))]
fig.legend(handles=handles,ncol=4,loc='upper right',bbox_to_anchor=(.985,.879),frameon=False,columnspacing=1.6)
for ax,label in zip(axes,('Peak gripper moment component (N·m)','External tip separation (1 ms samples)')):
    ax.set_title(label,fontsize=11,loc='left',weight='bold',pad=11)
    for i in [0,2]:
        ax.axhspan(i*3-.5,i*3+2.5,color='#eef3f7',zorder=-3)
    ax.set_ylim(11.5,-.5)
    ax.set_yticks([])
    ax.tick_params(axis='both',length=0,labelsize=9,pad=7)
    ax.spines[:].set_visible(False)
    ax.grid(axis='x',color='#d4dee6',lw=.8,zorder=-2)
axes[0].set_xlim(.75,max(1.05,max(float(r['peak_moment_Nm']) for r in rows)+.02))
axes[0].axvline(1.01,ls='--',color='#673649',lw=1.3)
axes[1].set_xlim(-6,max(int(r['separated_ticks']) for r in rows)*1.1)
axes[1].xaxis.set_major_locator(MaxNLocator(nbins=5,integer=True))
for i,(plant,plant_label) in enumerate(plants.items()):
    axes[0].text(-.685,3*i+1,plant_label,va='center',transform=axes[0].get_yaxis_transform(),
                 weight='bold',fontsize=10)
    for j,(condition,label) in enumerate(conditions.items()):
        y=3*i+j
        axes[0].text(-.055,y,label,ha='right',va='center',fontsize=9,
                     transform=axes[0].get_yaxis_transform())
        for solver,dy in zip(markers,(-.14,.14)):
            pair=[index[plant,condition,mode,solver] for mode in colors]
            for ax,field in zip(axes,('peak_moment_Nm','separated_ticks')):
                x=[float(r[field]) for r in pair]
                ax.plot(x,[y+dy]*2,color='#b0bec9',lw=.8,zorder=2)
                ax.scatter(x,[y+dy]*2,s=24,c=list(colors.values()),marker=markers[solver],
                           edgecolor='white',linewidth=.45,zorder=3)
fig.text(.035,.071,'Dashed line at 1.01 N·m includes the original 0.01 N·m allowance. Separation covers the full 2–6 s support phase.',fontsize=9)
fig.text(.035,.041,'The early and late pulses are 3.6 N peaks of opposite sign. Both runs share the same pre-pulse state as their unforced reference.',fontsize=9)
fig.savefig(root/'paired.png',dpi=160)
