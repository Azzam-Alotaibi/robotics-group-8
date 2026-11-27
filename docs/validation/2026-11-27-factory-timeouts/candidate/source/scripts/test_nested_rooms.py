"""Crossing an inner room's door must restore the containing room's label."""
from pathlib import Path
import sys
import math
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from perception.aruco_rooms import RoomLocator


def markers(doors):
    result={}
    for index,(room,y,span) in enumerate(doors):
        for side in (-1,1):
            result[len(result)]={'room':room,'x':side*span/2,'y':y,'yaw':-math.pi/2,'hits':5}
    return result


def walk(locator,known,points):
    return [locator.update(known,(x,y,0.)) for x,y in points]


class NestedRoomTests(unittest.TestCase):
    def test_leaving_sec_restores_the_already_entered_warehouse(self):
        known=markers([('W05',0,2),('SEC',3,1)])
        locator=RoomLocator()
        walk(locator,known,[(0,-1),(0,-.5),(0,.5),(0,2.5),(0,3.5)])
        self.assertEqual(locator.current,'SEC')
        walk(locator,known,[(0,2.5)])
        self.assertEqual(locator.current,'W05')

    def test_exiting_outer_door_clears_any_unobserved_nested_exit(self):
        known=markers([('W05',0,2),('SEC',3,1)]);locator=RoomLocator()
        walk(locator,known,[(0,-1),(0,.5),(0,3.5),(2,3.5),(2,2),(0,1),(0,-1)])
        self.assertIsNone(locator.current)

    def test_adjacent_room_does_not_inherit_the_room_already_left(self):
        known=markers([('A',0,2),('B',5,2)]);locator=RoomLocator()
        walk(locator,known,[(0,-1),(0,.5),(0,-1),(3,-1),(3,4),(0,4),(0,5.5)])
        self.assertEqual(locator.current,'B')
        walk(locator,known,[(0,4)])
        self.assertIsNone(locator.current)

    def test_multiple_nested_entries_unwind_in_observed_order(self):
        known=markers([('A',0,2),('B',3,2),('C',6,2)]);locator=RoomLocator()
        walk(locator,known,[(0,-1),(0,.5),(0,3.5),(0,6.5)])
        self.assertEqual(locator.current,'C')
        walk(locator,known,[(0,5)])
        self.assertEqual(locator.current,'B')
        walk(locator,known,[(0,2)])
        self.assertEqual(locator.current,'A')


if __name__=='__main__':unittest.main()
