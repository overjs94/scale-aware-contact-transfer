"""Build a paired outcome figure using only audited per-trial metrics."""
from pathlib import Path
import json

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np


def plot(folder):
    result = json.loads((folder/'summary.json').read_text())
    windows = json.loads((folder/'windows.json').read_text())
    records = result['ablation']
    columns = ['nominal']+[a+'_'+s for a in 'xyz' for s in ('positive','negative')]
    labels = ['No force','+X','−X','+Y','−Y','+Z','−Z']
    pairs = [(s,m) for m in ('ipopt','ci-ddp-merit') for s in ('off','on')]
    navy,teal,rust = '#19334a','#007571','#a23f10'
    fig, axes=plt.subplots(2,1,figsize=(10,6.4))
    fig.subplots_adjust(left=.245,right=.96,top=.742,bottom=.12,hspace=.76)
    fig.text(.055,.912,'Panel handover with and without source refinement margin',
             color=navy,weight='bold',fontsize=16)
    level=result['common_force_limits_N'][0]*result['protocol']['pulses']['fraction']
    floor=result['protocol']['control']['guard']['normal_reference_min_N']
    fig.text(.055,.86,f'RBY1 + RB5-850E    /    {level:.3f} N per direction    /    {floor:g} N reference floor    /    1 ms samples',
             color='#476477',fontsize=10)
    fig.text(.055,.045,'The six pulses start at 4 s. Each cell represents one run. No-force baselines are excluded from pulse success counts.',
             fontsize=9,color='#476477')
    for idx,ax in enumerate(axes):
        ax.set(xlim=(0,7),ylim=(4,0))
        ax.set_xticks(np.arange(7)+.5,labels)
        ax.xaxis.tick_top()
        ax.set_yticks(np.arange(4)+.5,['IPOPT   /   Off','IPOPT   /   On','CI-DDP   /   Off','CI-DDP   /   On'])
        ax.tick_params(length=0,colors=navy,labelsize=10,pad=8)
        for spine in ax.spines.values():
            spine.set_visible(False)
        ax.set_title(['Physical execution with no actuator saturation',
                      'Time with a required contact missing from 4 to 8 s (ms)'][idx],
                     fontsize=11,loc='left',pad=11,color=navy,weight='bold')
        for j,(s,m) in enumerate(pairs):
            for i,key in enumerate(columns):
                if idx==0:
                    passed=records[s][m][key]['execution_passed']
                    text='Pass' if passed else 'Fail'
                else:
                    d=windows[s][m][key]['windows']
                    count=sum(d[t]['ticks'] for t in ('pulse','post','handover'))
                    passed=count==0
                    text=str(count)
                ax.add_patch(Rectangle((i,j),1,1,facecolor='#d8f1e9' if passed else '#fce1d2',
                                       edgecolor='white',lw=2))
                ax.text(i+.5,j+.50,text,ha='center',va='center',color=teal if passed else rust,
                        fontsize=11,weight='bold')
        ax.axvline(1,lw=1,color='#8eabbc')
        ax.axhline(2,lw=1,color='#8eabbc')
    fig.savefig(folder/'ablation.png',dpi=155,facecolor='white')
    plt.close(fig)


if __name__=='__main__':
    folder = Path(__file__).resolve().parent
    plot(folder)
    if (folder/'floor10/windows.json').exists():
        plot(folder/'floor10')
