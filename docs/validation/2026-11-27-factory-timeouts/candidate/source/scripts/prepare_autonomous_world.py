"""Generate an autonomous factory world without altering the manual world."""
import argparse
from pathlib import Path
import re
import json
import math


def prepare(base,output,strategy='uniform',config='config/inspection_factory.json',site_size_m=None,external_room_signs=False):
    text=base.read_text(encoding='utf-8')
    start=text.index('DEF INSPECTION_ROBOT')
    head,body=text[:start],text[start:]
    values=['--slam','--rooms','--auto','--strategy',strategy,'--inspection-config',str(config).replace('\\','/')]
    args='controllerArgs [ '+' '.join(json.dumps(v) for v in values)+' ]'
    body,count=re.subn(r'controllerArgs\s*\[[^\]]*\]',lambda _:args,body,count=1)
    if count!=1: raise ValueError('Expected a robot controllerArgs field')
    boundary=''
    if site_size_m is not None:
        if len(site_size_m)!=2 or not all(math.isfinite(v) and v>2 for v in site_size_m):
            raise ValueError('Site dimensions must be two finite lengths above 2 m')
        if 'name "site_boundary_' in text:raise ValueError('Base world already contains site boundaries')
        width,height=site_size_m
        # Visible physical boundaries constrain exploration through sensors.
        # No site dimensions or world coordinates are sent to the robot.
        for name,x,y,sx,sy in [('west',-width/2,0,.2,height+.2),
                              ('east',width/2,0,.2,height+.2),
                              ('south',0,-height/2,width+.2,.2),
                              ('north',0,height/2,width+.2,.2)]:
            boundary+=f'\nSolidBox {{ translation {x} {y} .6 name "site_boundary_{name}" size {sx} {sy} 1.2 appearance PBRAppearance {{ baseColor .35 .4 .45 roughness 1 metalness 0 }} }}\n'
    result=head+body+boundary
    if external_room_signs:
        import sys
        sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
        from tools.complete_factory_signs import add_to_world
        result=add_to_world(result,output.parent)
    output.write_text(result,encoding='utf-8')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--base',type=Path,default=Path('worlds/pharmaceutical_plant.wbt'))
    p.add_argument('--output',type=Path,default=Path('worlds/pharmaceutical_plant_autonomous.wbt'))
    p.add_argument('--strategy',choices=('uniform','adaptive'),default='uniform')
    p.add_argument('--config',default='config/inspection_factory.json')
    p.add_argument('--site-size',type=float,nargs=2,metavar=('WIDTH','HEIGHT'),
                   help='Add physical perimeter barriers around a centred rectangular site')
    p.add_argument('--external-room-signs',action='store_true',help='Add external exits for marked rooms without changing collision geometry')
    a=p.parse_args();prepare(a.base,a.output,a.strategy,a.config,a.site_size,a.external_room_signs)
