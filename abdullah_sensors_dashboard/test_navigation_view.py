import math
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as N
import unittest

from navigation_view import equivalent_geometry, grid_record, load_trinary_pgm, matches_reference_grid


class NavigationViewTests(unittest.TestCase):
    def test_rotated_origin_grid_is_not_silently_reset(self):
        origin = N(position=N(x=2., y=-1., z=0.),
                   orientation=N(x=0., y=0., z=math.sqrt(.5), w=math.sqrt(.5)))
        msg = N(header=N(frame_id="map"), info=N(width=2,height=2,resolution=.05,origin=origin),
                data=[-1, 0, 100, 0])
        grid = grid_record(msg)
        self.assertAlmostEqual(grid["origin"]["yaw"], math.pi / 2)
        self.assertEqual(grid["data"], [-1,0,100,0])
        msg.data[0] = 101
        with self.assertRaises(ValueError):
            grid_record(msg)

    def test_saved_map_cells_and_geometry_must_both_match(self):
        with TemporaryDirectory() as tmp:
            p = Path(tmp) / "map.pgm"
            p.write_bytes(b"P5\n# top row in image\n2 2\n255\n" + bytes((0,254,205,254)))
            w,h,data = load_trinary_pgm(p, {"negate":0, "occupied_thresh":.65, "free_thresh":.196})
        self.assertEqual((w,h,data), (2,2,[-1,0,100,0]))
        ref = dict(width=w,height=h,data=data,frame_id="map",resolution=.05,origin={"x":0,"y":0,"yaw":0})
        shifted = dict(ref, origin={"x":.01,"y":0,"yaw":0})
        remapped = dict(ref, data=[0,0,100,0])
        self.assertTrue(matches_reference_grid(ref, ref))
        self.assertFalse(matches_reference_grid(ref, shifted))
        self.assertTrue(equivalent_geometry(ref, remapped))
        self.assertFalse(matches_reference_grid(ref, remapped))
