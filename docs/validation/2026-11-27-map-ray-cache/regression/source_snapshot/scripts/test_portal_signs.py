"""A marked room's secondary exit must be observable without layout input."""
import json
import math
from pathlib import Path
import sys
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from perception.aruco_rooms import RoomLocator
from tools.complete_factory_signs import complete


def portals(external=True):
    result={4:{'room':'RCV','x':-1.,'y':0.,'yaw':-math.pi/2,'hits':5},
            5:{'room':'RCV','x':1.,'y':0.,'yaw':-math.pi/2,'hits':5}}
    if external:
        result.update({22:{'room':'RCV','x':-1.65,'y':5.,'yaw':math.pi/2,'hits':5},
                       23:{'room':'RCV','x':1.65,'y':5.,'yaw':math.pi/2,'hits':5}})
    return result


class PortalTests(unittest.TestCase):
    def test_enter_one_door_leave_other_and_return(self):
        locator=RoomLocator();known=portals()
        self.assertEqual(len(locator.doors(known,locator.max_span)),2)
        for y in (-1,.5,4,6):locator.update(known,(0,y,0))
        self.assertIsNone(locator.current)
        locator.update(known,(0,4,0));self.assertEqual(locator.current,'RCV')
        locator.update(known,(0,-1,0));self.assertIsNone(locator.current)

    def test_unmarked_exit_cannot_be_invented_by_the_locator(self):
        locator=RoomLocator();known=portals(False)
        for y in (-1,.5,4,6):locator.update(known,(0,y,0))
        self.assertEqual(locator.current,'RCV')

    def inputs(self):
        return ((ROOT/'worlds/pharmaceutical_plant.wbt').read_text(encoding='utf-8'),
                json.loads((ROOT/'docs/factory_scene/plant_layout.json').read_text()),
                json.loads((ROOT/'perception/marker_ids.json').read_text()))

    def test_new_signs_preserve_all_old_ids_and_collision_geometry(self):
        original,layout,table=self.inputs();result,updated,extra=complete(original,layout,table)
        self.assertTrue(result.startswith(original));self.assertEqual(len(extra),2)
        self.assertEqual(result.count('boundingObject'),original.count('boundingObject'))
        self.assertEqual(result.count('SolidBox {'),original.count('SolidBox {'))
        for mid in range(22):self.assertEqual(table[str(mid)],updated[str(mid)])
        self.assertEqual({m['id'] for m in extra},{22,23})

    def test_signage_regeneration_is_idempotent(self):
        original,layout,table=self.inputs();first,table,_=complete(original,layout,table)
        second,table2,_=complete(first,layout,table)
        self.assertEqual(first,second);self.assertEqual(table,table2)

    def test_receiving_external_signs_face_the_outside(self):
        original,layout,table=self.inputs();_,_,extra=complete(original,layout,table)
        self.assertTrue(all(m['door']=='receiving_external' and m['room']=='RCV' for m in extra))
        self.assertTrue(all(m['x'] < -51 for m in extra))
        self.assertTrue(all(abs(-math.cos(m['yaw'])+1)<1e-8 for m in extra))


if __name__=='__main__':unittest.main()
