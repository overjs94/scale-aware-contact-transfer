"""Rebuild the measured wrist-load figure with NumPy and Matplotlib."""
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MultipleLocator
import numpy as np


def plot(folder):
    data = np.loadtxt(folder/'handover/feedback.csv', delimiter=',', skiprows=1)
    t = data[:,0]
    blue, orange, dark = '#05638b', '#c75223', '#142e42'
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(11, 6.7), height_ratios=(.72,1.5,1.5))
    fig.subplots_adjust(left=.105,right=.97,top=.84,bottom=.11,hspace=.4)
    fig.text(.105,.94,'Panel handover under a negative Y force',weight='bold',fontsize=18,color=dark)
    fig.text(.105,.886,'RBY1 + RB5-850E     /     1 ms samples     /     Unchanged plan for each controller comparison',
             color='#476477',fontsize=10)
    for ax in axes:
        ax.axvspan(3.75,4.25,color='#e5eff2',lw=0,zorder=-1)
        ax.set_xlim(2.,6.)
        ax.xaxis.set_major_locator(MultipleLocator(.5))
        ax.grid(axis='y',color='#d8e1e6',lw=.7)
        ax.spines[['top','left','right']].set_visible(False)
        ax.spines['bottom'].set_color('#c5d3db')
        ax.tick_params(labelsize=9,length=0,pad=6,colors=dark)
    axes[0].plot(t,data[:,1],lw=2,color=dark)
    axes[0].set_ylabel('Force (N)',fontsize=10,color=dark)
    axes[0].set_yticks([-3,0])
    axes[0].text(4.31,-2.6,'−3.039 N peak   /   0.50 s',fontsize=9,color=dark)
    axes[0].set_ylim(-3.35,.3)
    ymax = max(1.5, np.ceil(data[:,2::2].max()*2)/2)
    for ax, name, col in zip(axes[1:], ['CI-DDP','IPOPT'], [2,6]):
        ax.set_title(name, fontsize=11,weight='bold',loc='left',color=dark)
        ax.axhline(1.,lw=1,ls='--',color='#6a4459')
        for i, color, label in [(0,orange,'0.4 s'), (2,blue,'0.2 s')]:
            ax.plot(t,data[:,col+i],lw=1.15,color=color,label=label)
        ax.set_ylim(0.,ymax)
        ax.set_ylabel('Gripper moment\n(N·m)',fontsize=10,color=dark)
        ax.yaxis.set_major_locator(MultipleLocator(.5))
        ax.text(2.03,1.04,'1.0 N·m limit',fontsize=9,color='#6a4459')
    axes[1].legend(loc='lower right',bbox_to_anchor=(1.0,.99),ncol=2,frameon=False,
                   title='Admittance time constant',title_fontsize=9,fontsize=9)
    axes[2].set_xlabel('Time (s)',color=dark,labelpad=8)
    fig.text(.105,.012,'Moment is the largest absolute component at the contracted edge contact, in its local frame.',
             fontsize=9,color='#476477')
    fig.savefig(folder/'handover/feedback.png',dpi=170,facecolor='white')
    plt.close(fig)


if __name__ == '__main__':
    plot(Path(__file__).resolve().parent)
