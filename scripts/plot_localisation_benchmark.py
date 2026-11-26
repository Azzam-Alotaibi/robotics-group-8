"""Plot mean per-run RMSE; failed runs remain in the source summary."""
import argparse
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('summary',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if args.output.exists():parser.error('Output already exists; choose a new filename')
    data=json.loads(args.summary.read_text())
    complete=[r for r in data['runs'] if r['state']=='complete']
    if not complete:parser.error('No complete runs to plot')
    profiles=[p for p in data['profiles'] if any(r['profile']==p for r in complete)]
    x=np.arange(len(profiles));fig,axes=plt.subplots(1,2,figsize=(10,4.5))
    for ax,quantity,unit,factor in zip(axes,('position','heading'),('m','rad'),(1.,180/np.pi)):
        for method,offset,color in [('odometry',-.18,'#597a96'),('localisation',.18,'#bd6336')]:
            means=[];sd=[]
            for profile in profiles:
                values=[r[f'{method}_{quantity}_rmse_{unit}']*factor for r in complete if r['profile']==profile]
                means.append(np.mean(values));sd.append(np.std(values,ddof=1) if len(values)>1 else 0)
            ax.bar(x+offset,means,.36,yerr=sd,capsize=3,color=color,label=method.capitalize())
        ax.set_xticks(x,profiles);ax.set_ylabel('Mean run RMSE ('+('m' if unit=='m' else 'degrees')+')')
        ax.set_title(quantity.capitalize()+' error');ax.grid(axis='y',alpha=.2);ax.set_axisbelow(True)
    axes[0].legend(frameon=False)
    failed=len(data['runs'])-len(complete)
    fig.suptitle('Synthetic known-map replay: '+data['split'])
    fig.text(.5,.015,f'{len(complete)} complete runs; {failed} failures excluded from bars. Error bars: sample SD across runs. Not Webots.',ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.05,1,.94))
    args.output.parent.mkdir(parents=True,exist_ok=True)
    fig.savefig(args.output,dpi=160);plt.close(fig)


if __name__=='__main__':
    main()
