"""Plot recorded maps, estimated paths and measured samples after a run."""
import argparse
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def plot(run):
    run=Path(run)
    maps=list((run/'logs').glob('slam_*/map.json'))
    missions=list((run/'logs').glob('inspection_*.json'))
    if not maps or not missions:
        raise ValueError('No saved map and inspection result to plot')
    mission=json.loads(max(missions,key=lambda p:int(p.stem.split('_')[-1])).read_text())
    mapping=json.loads(maps[-1].read_text())
    grid=np.asarray(mapping['data']);resolution=mapping['resolution_m']
    x,y=mapping['origin_xy_m']
    extent=(x,x+grid.shape[1]*resolution,y,y+grid.shape[0]*resolution)
    background=np.where(grid<0,.5,1-grid)
    figure,axes=plt.subplots(1,2,figsize=(12,5),constrained_layout=True)
    for axis in axes:
        axis.imshow(background,origin='lower',extent=extent,cmap='gray',vmin=0,vmax=1)
        axis.set(xlabel='Map x (m)',ylabel='Map y (m)',aspect='equal')
    paths={'mapping':[],'localising':[]}
    for file in (run/'logs').glob('robot_data*.jsonl'):
        with file.open(encoding='utf-8') as stream:
            for line in stream:
                try:row=json.loads(line)
                except ValueError:continue
                estimate=row.get('pose_estimate') or {};pose=estimate.get('pose')
                if row.get('type')=='sample' and pose and estimate.get('mode') in paths:
                    paths[estimate['mode']].append([pose['x_m'],pose['y_m']])
    for mode,label,color in [('mapping','Online SLAM path','#1b729f'),
                             ('localising','Localised inspection path','#29845c')]:
        if paths[mode]:
            points=np.asarray(paths[mode]);axes[0].plot(points[:,0],points[:,1],lw=1,color=color,label=label)
    axes[0].scatter([0],[0],marker='*',s=100,c='#e5a52d',edgecolors='black',label='Entrance')
    axes[0].set_title('Learned map and estimated motion')
    axes[0].legend(fontsize=8)
    samples=mission.get('samples',[])
    if samples:
        points=np.array([sample['position_m'] for sample in samples])
        temperatures=np.array([sample['mean_c'] for sample in samples])
        measured=axes[1].scatter(points[:,0],points[:,1],c=temperatures,cmap='inferno',s=42,edgecolors='white',linewidths=.4)
        figure.colorbar(measured,ax=axes[1],label='Measured temperature (C)',shrink=.8)
        hot=np.array([sample.get('confirmed_above_threshold',False) for sample in samples])
        if hot.any():axes[1].scatter(points[hot,0],points[hot,1],s=115,facecolors='none',edgecolors='#00b6e5',label='Confirmed above threshold')
        if hot.any():axes[1].legend(fontsize=8)
    axes[1].set_title(f"{mission['strategy'].title()} sampling: {len(samples)} recorded points")
    acceptance_path=run/'acceptance.json'
    accepted=json.loads(acceptance_path.read_text()).get('accepted') if acceptance_path.exists() else None
    figure.suptitle('Temperature inspection | '+('PASS' if accepted else 'not accepted / not audited'))
    destination=run/'demo-results.png'
    figure.savefig(destination,dpi=180)
    plt.close(figure)
    return destination


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    print(plot(parser.parse_args().run))
