"""Add observable exits for marked rooms, during scene construction only.

The robot receives only the id-to-room table, never this layout or positions.
Existing internal marker IDs remain stable; external pairs are appended.
"""
import json
import math
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'tools'))
from place_markers import load_walls,doors_of,wall_under,BOARD,WALL_GAP,BOARD_THICK
from make_markers import marker_node,write_textures


def complete(world,layout,table):
    walls=load_walls(world)
    marked=set(table.values());extra=[];ids={str(k):v for k,v in table.items()}
    # Preserve the established 0..21 assignments even when this is regenerated.
    next_id=22
    for room in sorted(layout['rooms'],key=lambda r:r['code']):
        if room['code'] not in marked:continue
        for door,(nx,ny) in doors_of(room,layout['doors']):
            if 'external' not in door['code']:continue
            for side,along in ((-1,door['lo']-.05-BOARD/2),(1,door['hi']+.05+BOARD/2)):
                wall,thickness=wall_under(walls,door,along-BOARD/2,along+BOARD/2)
                if wall is None:raise ValueError('No supporting wall for external room sign')
                offset=thickness/2+WALL_GAP+BOARD_THICK/2
                x,y=((along,door['coord']+ny*offset) if door['orientation']=='h'
                     else (door['coord']+nx*offset,along))
                if str(next_id) in ids and ids[str(next_id)]!=room['code']:
                    raise ValueError('External marker ID conflicts with existing room table')
                ids[str(next_id)]=room['code']
                extra.append({'id':next_id,'room':room['code'],'door':door['code'],
                              'x':round(x,4),'y':round(y,4),'z':.351,
                              'yaw':math.atan2(-ny,-nx),'side':side})
                next_id+=1
    if next_id>50:raise ValueError('ArUco dictionary capacity exceeded')
    present=[f'name "aruco_{m["id"]}"' in world for m in extra]
    if any(present) and not all(present):raise ValueError('Partially installed external marker pair')
    if not any(present):
        world+='\n'+'\n'.join(marker_node(m['id'],m['x'],m['y'],m['z'],m['yaw']) for m in extra)+'\n'
    return world,ids,extra


def add_to_world(world,output_directory):
    layout=json.loads((ROOT/'docs/factory_scene/plant_layout.json').read_text())
    table_path=ROOT/'perception/marker_ids.json';table=json.loads(table_path.read_text())
    result,table,extra=complete(world,layout,table)
    table_path.write_text(json.dumps(table,indent=1),encoding='utf-8')
    write_textures(str(Path(output_directory)/'textures'),ids=[m['id'] for m in extra])
    (Path(output_directory)/'factory_external_markers.json').write_text(json.dumps(extra,indent=2),encoding='utf-8')
    return result
