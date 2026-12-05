"""Remove the reduced factory's outdoor apron and seal its indoor outline."""
import copy
import re


# Indoor rooms and connecting corridors only, in the reduced world frame.
FLOOR_RECTS = ((-20.,0.,-7.5,6.5),(-25.5,-2.,6.5,11.),
               (-25.5,-20.,-6.,6.5),(-20.,-2.,-12.,-7.5),
               (-21.5,-20.,-7.5,-6.))
OUTLINE = ((-20.,-12.),(-2.,-12.),(-2.,-7.5),(0.,-7.5),
           (0.,6.5),(-2.,6.5),(-2.,11.),(-25.5,11.),
           (-25.5,-6.),(-21.5,-6.),(-21.5,-7.5),(-20.,-7.5))


def remove_outer_roads(world, layout, *, rectangles=FLOOR_RECTS, outline=OUTLINE, expected_regions=31):
    """Keep all 31 regions; replace the apron floor with bounded solid slabs."""
    from tools.make_half_size_factory import nodes,field,direct,fmt
    if len(layout['rooms'])!=expected_regions:
        raise ValueError('Unexpected region count for the selected outline')
    for room in layout['rooms']:
        a,b,c,d=room['bounds']
        for x,y in ((a+.001,c+.001),(a+.001,d-.001),(b-.001,c+.001),(b-.001,d-.001)):
            if not any(xa<=x<=xb and ya<=y<=yb for xa,xb,ya,yb in rectangles):
                raise ValueError('Room lies outside the retained indoor outline')
    material='appearance PBRAppearance { baseColor .48 .52 .53 roughness 1 metalness 0 }'
    slabs=[]
    for i,(xa,xb,ya,yb) in enumerate(rectangles):
        slabs.append(f'SolidBox {{ name "indoor_floor_{i}" translation {(xa+xb)/2} {(ya+yb)/2} -0.05 '
                     f'size {xb-xa} {yb-ya} 0.1 {material} }}')
    edits=[];floor_count=0
    for node in nodes(world):
        if node['kind']=='Floor':
            edits.append((node['start'],node['end'],'\n'.join(slabs)));floor_count+=1
        elif node['kind']=='SolidBox':
            name=re.search(r'\bname\s+"([^"]+)"',direct(world,node))
            if not name:continue
            if name[1].startswith('site_boundary_') or name[1]=='reduced_east_boundary':
                edits.append((node['start'],node['end'],''))
            elif name[1].startswith('wall_'):
                position=field(world,node,'translation',3);size=field(world,node,'size',3)
                p=position[2];s=size[2]
                # Clip only existing axis-aligned walls outside the new outline.
                # Expanded rectangles retain the original outer wall thickness.
                pieces=[]
                for xa,xb,ya,yb in rectangles:
                    x0=max(p[0]-s[0]/2,xa-.05);x1=min(p[0]+s[0]/2,xb+.05)
                    y0=max(p[1]-s[1]/2,ya-.05);y1=min(p[1]+s[1]/2,yb+.05)
                    if x1-x0>1e-6 and y1-y0>1e-6:
                        pieces.append((x0,x1,y0,y1))
                # Avoid splitting walls already wholly inside any one rectangle.
                if any(abs(x1-x0-s[0])<1e-6 and abs(y1-y0-s[1])<1e-6 for x0,x1,y0,y1 in pieces):
                    continue
                replacements=[]
                for i,(x0,x1,y0,y1) in enumerate(pieces):
                    text=world[node['start']:node['end']]
                    for start,end,value in sorted([
                        (position[0]-node['start'],position[1]-node['start'],fmt([(x0+x1)/2,(y0+y1)/2,p[2]])),
                        (size[0]-node['start'],size[1]-node['start'],fmt([x1-x0,y1-y0,s[2]]))],reverse=True):
                        text=text[:start]+value+text[end:]
                    if i:text=text.replace(f'name "{name[1]}"',f'name "{name[1]}_outline_{i}"',1)
                    replacements.append(text)
                edits.append((node['start'],node['end'],'\n'.join(replacements)))
    if floor_count!=1:raise ValueError('Expected exactly one outdoor floor')
    for start,end,value in sorted(edits,reverse=True):world=world[:start]+value+world[end:]
    for i,((x0,y0),(x1,y1)) in enumerate(zip(outline,outline[1:]+outline[:1])):
        world+=f'\nSolidBox {{ name "indoor_outline_{i}" translation {(x0+x1)/2} {(y0+y1)/2} 1.4 '
        world+=f'size {abs(x1-x0)+.09 if y0==y1 else .09} {abs(y1-y0)+.09 if x0==x1 else .09} 2.8 '
        world+='appearance PBRAppearance { baseColor .78 .82 .84 roughness .9 metalness 0 } }\n'
    result=copy.deepcopy(layout)
    xs=[p[0] for p in outline];ys=[p[1] for p in outline]
    result['floor_m']=[max(xs)-min(xs)+.1,max(ys)-min(ys)+.1]
    result['floor_center_m']=[(max(xs)+min(xs))/2,(max(ys)+min(ys))/2]
    result['indoor_floor_rectangles_m']=[list(rect) for rect in rectangles]
    result['indoor_outline_xy_m']=[list(point) for point in outline]
    result['outdoor_roads_removed']=True
    result['scope']+='; exterior apron removed and indoor perimeter sealed'
    # These two former exterior entrances are now closed by the perimeter.
    result['doors']=[door for door in result['doors'] if not (
        (door['orientation']=='h' and door['coord']==-12.) or
        (door['orientation']=='v' and door['coord']==-25.5))]
    return world,result
