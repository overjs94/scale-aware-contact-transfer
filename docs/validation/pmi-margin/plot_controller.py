"""Regenerate the fixed-plan controller comparison from the measured traces."""
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.ticker import MultipleLocator
import numpy as np


def plot(folder):
    traces = np.load(folder/'controller.npz')
    dark, blue, warm = '#19334a','#007571','#c04c17'
    fig, axes = plt.subplots(2, 1, figsize=(10,6.35))
    fig.subplots_adjust(left=.095, right=.964, top=.77, bottom=.115, hspace=.47)
    fig.text(.09,.921,'RB5-850E support during a three-arm lift',color=dark,fontsize=18,weight='bold')
    fig.text(.09,.87,'RBY1 + RB5    /    Same IPOPT plan    /    1 ms samples    /    −3.039 N pulse along world Y',
             fontsize=10,color='#476477')
    for i,ax in enumerate(axes):
        ax.grid(axis='y',color='#d8e1e6',lw=.7)
        ax.spines[['left','right','top']].set_visible(False)
        ax.spines['bottom'].set_color('#b6c5ce')
        ax.tick_params(labelsize=9,colors=dark,length=0,pad=6)
        ax.set_axisbelow(True)
        ax.set_facecolor('#f9fbfc')
        ax.xaxis.set_major_locator(MultipleLocator(1 if i==0 else .5))
    for key,name,color in [('prior','Previous controller',warm),('guarded','Effort-aware controller',blue)]:
        y=abs(traces[key+'_elbow_Nm'])
        axes[0].plot(np.arange(len(y))*.001,y,color=color,lw=1.15,label=name)
        n=traces[key+'_normal_N']
        axes[1].plot(2+np.arange(len(n))*.001,n,color=color,lw=1.05)
    for ax in axes:
        ax.axvspan(3.75,4.25,color='#dce9f2',lw=0,zorder=0)
    axes[0].set(xlim=(0,8),ylim=(0,11.2),yticks=[0,2,4,6,8,10])
    axes[0].axhline(10,color=dark,ls='--',lw=.85)
    axes[0].text(7.91,10.22,'Model limit',ha='right',fontsize=9,color=dark)
    axes[0].set_title('Elbow effort magnitude  (N·m)',fontsize=11,weight='bold',loc='left',color=dark,pad=9)
    axes[0].legend(loc='lower right',bbox_to_anchor=(1,1.02),ncols=2,frameon=False,
                   borderaxespad=0,labelcolor=dark,fontsize=10)
    axes[1].set_title('Normal force during shared support  (N)',fontsize=11,weight='bold',loc='left',color=dark,pad=9)
    axes[1].set(xlim=(2,6),ylim=(-.55,10.6),yticks=[0,2,4,6,8,10])
    axes[1].set_xlabel('Simulation time (s)',fontsize=10,labelpad=8,color=dark)
    axes[1].text(4.,9.6,'Pulse',ha='center',fontsize=9,color=dark)
    fig.savefig(folder/'controller.png',dpi=155,facecolor='white')
    plt.close(fig)


if __name__ == '__main__':
    plot(Path(__file__).resolve().parent)
