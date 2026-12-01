"""Five marked storage rooms off a shared corridor, in Webots world coordinates."""
import math


# Each side specifies room widths, depths and doorway offsets from room centre, in metres.
LAYOUTS = (
    (((3., 3., 3.), (2.6, 2.6, 2.6), (0., 0., 0.)),
     ((4.5, 4.5), (2.5, 2.5), (-.35, .35))),
    (((4., 5.), (2.4, 3.), (.55, -.65)),
     ((2.8, 3.4, 2.8), (2.5, 2.9, 2.3), (-.15, .4, .15))),
    (((2.6, 3.5, 2.9), (2.3, 3.1, 2.5), (.1, -.45, .25)),
     ((5.2, 3.8), (3.1, 2.3), (1., -.55))),
)


def five_room_layout(layout):
    """Return wall/rack boxes, marker positions and ground-truth room interiors."""
    north, south = LAYOUTS[layout]
    left, right = -4.5, 4.5
    half_wall = .08
    half_door = .72
    boxes, rooms, markers = [], [], []

    def add(name, x0, x1, y0, y1, height=2.5):
        boxes.append({'name': name, 'bounds': [x0, x1, y0, y1], 'height_m': height})

    for x in (left, right):
        add(f'corridor_end_{x}', x-half_wall, x+half_wall, -2.5, -.5)
    for sign, front, side, (widths, depths, offsets) in (
            (1, -.5, 'south', north), (-1, -2.5, 'north', south)):
        x = left
        for i, (width, depth, offset) in enumerate(zip(widths, depths, offsets, strict=True)):
            index = len(rooms)
            code = f'W{index+1:02}'
            end = x + width
            back = front + sign*depth
            door = (x + end)/2 + offset
            required_depth = max(depths[i-1], depth) if i else depth
            y0, y1 = sorted((front, front + sign*required_depth))
            add(f'{code}_left', x-half_wall, x+half_wall, y0-half_wall, y1+half_wall)
            y0, y1 = sorted((front, back))
            if i == len(widths)-1:
                add(f'{code}_right', end-half_wall, end+half_wall, y0-half_wall, y1+half_wall)
            add(f'{code}_back', x, end, back-half_wall, back+half_wall)
            add(f'{code}_door_left', x, door-half_door, front-half_wall, front+half_wall)
            add(f'{code}_door_right', door+half_door, end, front-half_wall, front+half_wall)
            rack = x+.85 if (index+layout)%2 == 0 else end-.85
            rack_y = back - sign*.29
            add(f'{code}_storage_rack', rack-.55, rack+.55, rack_y-.19, rack_y+.19, 1.35)
            ids = [12 + 2*index, 13 + 2*index]
            for mid, marker_x in zip(ids, (door-half_door-.15, door+half_door+.15)):
                markers.append({'id': mid, 'x': marker_x, 'y': front-sign*(half_wall+.005),
                                'yaw': sign*math.pi/2})
            rooms.append({'code': code, 'bounds': [x+half_wall, end-half_wall, y0+half_wall, y1-half_wall],
                          'door_side': side, 'door_centre_m': [door, front], 'marker_ids': ids})
            x = end
    return {'layout': layout, 'bounds': [left, right, -2.5-max(south[1]), -.5+max(north[1])],
            'spawn': [0., -1.5, math.pi/2], 'rooms': rooms, 'markers': markers, 'boxes': boxes}
