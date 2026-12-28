"""Regression checks for the offline experiment. No online entry points."""
import json
import math
import unittest
import run


class HeightExperiment(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        run.build()
        cls.inputs = json.loads((run.HERE/'cases.json').read_text())
        cls.cases = {args[0]:run.evaluate(*args,run.CONFIG) for args in run.experiments(cls.inputs)}

    def test_populations(self):
        for group,total,passed in [('scan',9,8), ('isolated',7,6), ('urban',10,6), ('control',2,0)]:
            rows = [r for r in self.cases.values() if r['group']==group]
            self.assertEqual(len(rows),total)
            self.assertEqual(sum(r['solve']['status']=='ok' for r in rows),passed)
        for key,baseline in self.inputs['scan'].items():
            r = self.cases[key]
            self.assertEqual(r['group']=='scan',baseline['success'])
            if baseline['success']:
                self.assertEqual(r['knots'],baseline['knots'])
                self.assertEqual(r['poles'],baseline['poles'])
                self.assertEqual(r['baseline']['hits'],baseline['hits'])

    def test_reconstruct_from_shared_knots(self):
        # Independent uniform cubic evaluator. C++ uses the project's De Boor code.
        for r in self.cases.values():
            if not r['candidate']:
                continue
            n = len(r['poles'])
            dt = r['knots'][4] - r['knots'][3]
            self.assertAlmostEqual(r['time'],(n-3)*dt,places=8)
            self.assertEqual(len(r['z']),n)
            for p in r['trace']:
                t = p[0]/dt
                i = max(0,min(math.floor(t),n-4))
                u = t-i
                weights = [(1-u)**3, 4-6*u*u+3*u**3, 1+3*u+3*u*u-3*u**3, u**3]
                for j,col in enumerate([1,2,3,8]):
                    values = [r['poles'][i+k][j] if j<3 else r['z'][i+k] for k in range(4)]
                    self.assertAlmostEqual(sum(v*w for v,w in zip(values,weights))/6,
                                           p[col],delta=2e-6,msg=r['id'])

    def test_platform_boundaries_and_limits(self):
        for r in self.cases.values():
            if r['solve']['status']!='ok':
                self.assertFalse(r['z'])
                continue
            self.assertEqual(r['candidate']['flags'],[])
            for values, p in [(r['z'][:3],r['trace'][0]),(r['z'][-3:],r['trace'][-1])]:
                self.assertEqual(min(values),max(values))
                self.assertAlmostEqual(values[0],run.ground(r['terrain'],p[1])+.4,delta=1e-6)
            self.assertLessEqual(r['candidate']['peak'],.080001)
            self.assertLessEqual(r['candidate']['angle'],30.00001)
            self.assertGreaterEqual(r['candidate']['margin'],-1e-6)
            self.assertEqual(r['candidate']['hits'],0)
            self.assertLessEqual(r['candidate']['accel'],1.50001)

    def test_flat_and_ramp(self):
        for d in ('fwd','rev'):
            flat = self.cases['flat_'+d]
            self.assertLess(max(abs(z-.4) for z in flat['z']),1e-8)
            self.assertLess(self.cases['ramp_'+d]['candidate']['rmse'],.003)

    def test_both_directions_and_ablation(self):
        for d,hits in [('fwd',9),('rev',10)]:
            self.assertEqual(self.cases['split_'+d]['baseline']['hits'],hits)
            for key in ('late','split'):
                r = self.cases[key+'_'+d]
                self.assertLess(r['candidate']['raw_rmse'],r['baseline']['raw_rmse'])
                self.assertLess(r['candidate']['rmse'],r['baseline']['rmse'])
                self.assertGreater(r['relaxed']['hits'],0)
                self.assertLess(r['relaxed']['rmse'],r['candidate']['rmse'])
                self.assertEqual(r['control']['status'],'recheck')
        self.assertEqual(self.cases['late_fwd']['relaxed']['hits'],54)

    def test_rise_then_fall(self):
        for d in ('fwd','rev'):
            r=self.cases['hump_'+d]
            self.assertEqual(r['group'],'isolated')
            self.assertAlmostEqual(max(p[3] for p in r['trace']),.4)
            self.assertGreater(max(p[8] for p in r['trace']),.8)

    def test_conflicts_are_distinct(self):
        for d in ('fwd','rev'):
            for key in ('uneven','S01'):
                self.assertEqual(self.cases[key+'_'+d]['solve']['status'],'envelope')
            self.assertEqual(self.cases['S01_'+d]['control']['status'],'grade')
            for key in ('I01','tall'):
                self.assertEqual(self.cases[key+'_'+d]['solve']['status'],'step')
        self.assertAlmostEqual(self.cases['I01_fwd']['solve']['excess'],.011)
        self.assertAlmostEqual(self.cases['uneven_fwd']['solve']['x'],.62)
        self.assertAlmostEqual(self.cases['uneven_fwd']['solve']['excess'],.0061666667)

    def test_impossible_horizontal_acceleration(self):
        r=self.cases['flat_fwd']
        result,z,_=run.sample(r['terrain'],r['poles'],[v*.5 for v in r['knots']],run.CONFIG)
        self.assertEqual(result['status'],'xy_acceleration')
        self.assertEqual(z,[])


if __name__=='__main__':
    unittest.main()
