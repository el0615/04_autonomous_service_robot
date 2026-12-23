"""Offline tests. ROS, a running robot, and a workspace build are unnecessary."""
import math
import unittest
import sys
from pathlib import Path
from types import SimpleNamespace as N

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from p4_corner_speed import Gate, Shape, Route, Session, project, PERCENT


class TestPreview(unittest.TestCase):
    def test_translation_rotation_reflection(self):
        for sign in [-1,1]:
            for angle in [0, math.pi, .27, -2.9]:
                c, s = math.cos(angle), math.sin(angle)
                path = np.array([[0,0],[1,0],[1,4*sign]]) @ [[c,s],[-s,c]] + [51,28]
                shape = Route(path).at(51,28)
                self.assertAlmostEqual(shape.bend, sign*90, places=6)

    def test_s_bend_does_not_cancel(self):
        route = Route([[0,0],[.55,0],[.55,1.65],[2,1.65]])
        self.assertGreater(abs(route.at(0,0).bend),80)

    def test_straight_and_short(self):
        self.assertAlmostEqual(Route([[0,0],[0,0],[8,0]]).at(1,0).bend,0)
        self.assertIsNone(Route([[0,0],[.6,0]]).at(0,0))
        self.assertIsNone(Route([[0,0],[8,0]]).at(0,.7))
        with self.assertRaises(ValueError):
            Route([[0,0],[np.nan,1]])

    def test_replans_and_two_turns(self):
        # A 10 m aisle, a left turn, another aisle and a right turn.
        p = np.array([[0.,0.],[10.,0.],[10.,10.],[20.,10.]])
        for d, count in ((10.,2),(2.,1)):
            p[2:,1] = d
            gate = Gate()
            events = []
            for n,dist in enumerate(np.arange(0,20+d-.1,.035)):
                x,y,h = (dist,0,0) if dist<10 else ((10,dist-10,math.pi/2)
                         if dist<10+d else (dist-d,d,0))
                if n%20==0:
                    path = Route(p)
                event = gate.update(.05*n,path.at(x,y),h,.7,0)
                if event:
                    events.append(event)
            self.assertEqual(events,['limit','release']*count)

    def test_short_horizon_turn(self):
        self.assertGreater(Route([[0,0],[.6,0],[.6,.55]]).at(0,0).bend,80)

    def test_tf_wrap_and_gaps(self):
        tf = [(1,1,2,3.13),(1.1,1,2,-3.13)]
        np.testing.assert_allclose(project([1.05,1,0,0],tf)[:2],[0,2],atol=1e-6)
        self.assertIsNone(project([2,0,0,0],tf))
        self.assertIsNone(project([1.05,0,0,0],[(1,0,0,0),(1.5,0,0,0)]))


class TestGate(unittest.TestCase):
    def setUp(self):
        self.g = Gate()
        self.bent = Shape(-45,0,10,0)
        self.flat = Shape(0,0,10,0)
        self.assertEqual(PERCENT,70)

    def hold(self):
        for t in [0,.05,.1]:
            e = self.g.update(t,self.bent,0,.7,0)
        self.assertEqual(e,'limit')

    def test_interrupted_and_noisy(self):
        for i in range(100):
            self.assertIsNone(self.g.update(i*.05,self.bent if i%2 else self.flat,0,.8,0))
        self.g.update(5,self.bent,0,.7,0)
        self.assertIsNone(self.g.update(5.5,self.bent,0,.7,0))

    def test_invalid_does_not_release(self):
        self.hold()
        for i in range(150):
            self.assertIsNone(self.g.update(.15+i*.05,None,0,.7,0))
        self.assertTrue(self.g.limited)
        self.assertEqual(self.g.travel,0)

    def test_heading_and_wz(self):
        self.hold()
        for i in range(250):
            self.assertIsNone(self.g.update(.15+i*.05,self.flat,1.3 if i<150 else 0,.7,
                                            0 if i<150 else -.24))
        events=[self.g.update(12.65+i*.05,self.flat,0,.7,0) for i in range(20)]
        self.assertEqual(events.count('release'),1)

    def test_idle_cleanup(self):
        s = Session()
        s.tf.append((1.,0,0,0))
        s.active = True
        s.gate.limited = True
        s.on_status(N(status_list=[N(status=4)]))
        for i in range(16):
            t = 1+i*.05
            s.tf.append((t,0,0,0))
            s.od = (t,0,0,0,.05 if i<5 else .001,0)
            s.tick()
            if i<15:
                self.assertFalse(s.event)
        self.assertEqual(s.event,'idle_release')

    def test_foreign_speed(self):
        s = Session()
        msg = N(header=N(stamp=N(sec=3,nanosec=8),frame_id='map'),
                percentage=True,speed_limit=70.)
        s.pending[(3,8,'map',True,70.)] = 123.
        s.speed_input(msg)
        self.assertFalse(s.fault)
        s.speed_input(msg)
        self.assertTrue(s.fault)

    def test_time_reset(self):
        s = Session()
        for n in [10,11,0]:
            s.on_clock(N(clock=N(sec=n,nanosec=0)))
        self.assertTrue(s.fault)


if __name__ == '__main__':
    unittest.main()
