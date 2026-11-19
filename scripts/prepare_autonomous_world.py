"""Generate an autonomous factory world without altering the manual world."""
import argparse
from pathlib import Path
import re
import json


def prepare(base,output,strategy='uniform',config='config/inspection_factory.json'):
    text=base.read_text(encoding='utf-8')
    start=text.index('DEF INSPECTION_ROBOT')
    head,body=text[:start],text[start:]
    values=['--slam','--rooms','--auto','--strategy',strategy,'--inspection-config',str(config).replace('\\','/')]
    args='controllerArgs [ '+' '.join(json.dumps(v) for v in values)+' ]'
    body,count=re.subn(r'controllerArgs\s*\[[^\]]*\]',lambda _:args,body,count=1)
    if count!=1: raise ValueError('Expected a robot controllerArgs field')
    output.write_text(head+body,encoding='utf-8')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--base',type=Path,default=Path('worlds/pharmaceutical_plant.wbt'))
    p.add_argument('--output',type=Path,default=Path('worlds/pharmaceutical_plant_autonomous.wbt'))
    p.add_argument('--strategy',choices=('uniform','adaptive'),default='uniform')
    p.add_argument('--config',default='config/inspection_factory.json')
    a=p.parse_args();prepare(a.base,a.output,a.strategy,a.config)
