"""Asset coordinates and recorded-state exchange. No simulator or policy needed."""
import json
import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import isaac

BENCHMARK = Path(os.environ.get('STAIRS_BENCHMARK',isaac.URBAN.parents[1]))


@unittest.skipUnless((BENCHMARK/'urban/assets/catalog.json').exists(),'needs Urban Stairs assets')
class AssetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        isaac.build()
        cls.plans={}
        for scene in isaac.SCENES:
            geom,meta=isaac.scene_profile(scene,BENCHMARK)
            for way in ('up','down'):
                cls.plans[scene,way]=isaac.export_plan(scene,way,geom,meta)

    def test_both_directions(self):
        for (scene,way),plan in self.plans.items():
            expected={'I01':'step','S01':'envelope'}.get(scene,'ok')
            self.assertEqual(plan['solve']['status'],expected)
            if expected!='ok':
                with self.assertRaises(ValueError):
                    isaac.reference(plan,0.)
                continue
            for t,edge in [(0,'start_surface'),(plan['duration'],'end_surface')]:
                ref=isaac.reference(plan,t)
                self.assertAlmostEqual(ref['x'],plan[edge][0])
                self.assertAlmostEqual(ref['y'],plan[edge][1])
                self.assertAlmostEqual(ref['z'],plan[edge][2]+.4)
                self.assertAlmostEqual(ref['vx_world'],0.)
            middle=isaac.reference(plan,plan['duration']/2)
            sign=1 if way=='up' else -1
            self.assertAlmostEqual(middle['vx_world'],.48*sign)
            self.assertAlmostEqual(math.cos(math.radians(middle['yaw_deg'])),sign)
            self.assertNotIn('vz',middle)

    def test_no_trajectory_for_rejection(self):
        with TemporaryDirectory() as tmp:
            path=Path(tmp)/'test'
            isaac.save_plan(self.plans['I01','up'],path)
            self.assertFalse((path/'reference.csv').exists())
            self.assertNotIn('poles',json.loads((path/'plan.json').read_text()))
            with self.assertRaises(FileExistsError):
                isaac.save_plan(self.plans['S02','up'],path)

    def test_time_grid_and_height_comparison(self):
        with TemporaryDirectory() as tmp:
            for way in ('up','down'):
                path=Path(tmp)/way
                plan=self.plans['S02',way]
                isaac.save_plan(plan,path)
                poses=isaac.load_poses(path/'reference.csv')
                self.assertEqual(poses[-1][0],plan['duration'])
                self.assertTrue(all(0 < b[0]-a[0] <= .02000001 for a,b in zip(poses,poses[1:])))
                self.assertLess(isaac.compare(plan,poses)['z_rmse_m'],1e-6)
                offset=[(2*t,x,y,z+.07) for t,x,y,z in poses]
                stats=isaac.compare(plan,offset)
                self.assertAlmostEqual(stats['z_rmse_m'],.07,places=5)
                self.assertAlmostEqual(stats['longitudinal_coverage'],1.)
                self.assertLess(isaac.compare(plan,poses[:200])['longitudinal_coverage'],.5)

    def test_wrong_direction_stationary_and_unknown_scene(self):
        plan=self.plans['S02','up']
        for poses in [[(0,3.92,0,3.1),(1,3.7,0,3.1)],[(0,-3.92,0,.4),(1,-3.92,0,.4)]]:
            with self.assertRaises(ValueError):
                isaac.compare(plan,poses)
        with self.assertRaises(ValueError):
            isaac.scene_profile('C02',BENCHMARK)

    def test_npz_roundtrip(self):
        try:
            import numpy as np
        except ImportError:
            self.skipTest('NumPy only needed for NPZ')
        with TemporaryDirectory() as tmp:
            f=Path(tmp)/'trajectory.npz'
            plan=self.plans['straight_stairs_001','down']
            ts=np.linspace(0,plan['duration'],301)
            points=[isaac.reference(plan,t) for t in ts]
            np.savez_compressed(f,time=ts,xyz=[[p['x'],p['y'],p['z']] for p in points])
            result=isaac.compare(plan,isaac.load_poses(f))
            self.assertLess(result['z_rmse_m'],1e-6)
            self.assertEqual(result['used'],301)


if __name__=='__main__':
    unittest.main()
