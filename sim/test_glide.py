"""Raw HG frames -> feedback mailbox -> processor -> in-memory encoded targets. No endpoints."""
import sys, unittest
from pathlib import Path
base=Path(__file__).resolve().parent
sys.path[:0]=[str(base/'field'),str(base.parents[2]/'local/windows-sdk')]
import numpy as np
from cadence import Feedback, Processor, Job, MS
from verify_handover import message, replay, faults
from handover import Session
from policy import STAND
from net import load
from fsm import X,Y,REAR,FLIP
from release_check import require_motion_release,validate

class Test(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.nets=load()

    def setUp(self):
        self.s=Session(self.nets)
        self.f=self.s.fsm
        self.m=Feedback()
        self.worker=Processor(self.s)
        self.ns=0
        self.f.last=0.
        self.f.enter('GLIDE',None)

    def feed(self,key=0,stick=0.,wheels=(0.,0.),ms=20,absent=False):
        self.ns+=ms*MS
        d=np.zeros(45)
        d[:12]=STAND
        d[30:32]=wheels
        d[32:36]=[2**-.5,0.,-2**-.5,0.]
        d[39:41]=key,stick
        msg=message(d,self.ns//MS,self.s.crc)
        if absent:msg.wireless_remote=[0]*40
        self.m.feed(msg,self.ns,False)

    def step(self,*a,**kw):
        self.feed(*a,**kw)
        m=self.m
        return self.worker.step(Job(self.ns,m.stamp,m.sample,m.remote,m.epoch,False,
                                    m.break_hold,y_seq=m.y_seq,radio_valid=not m.rc_lost))

    def test_first_frame_real_net(self):
        seen=[]
        orig=self.f.actor.net
        def watch(obs,h,c):
            seen.append(c.copy())
            return orig(obs,h,c)
        self.f.actor.net=watch
        self.step(REAR,1.)
        np.testing.assert_equal(seen[0],[.5,0.,0.])
        self.assertEqual(self.step(absent=True).glide['vx'],0.)

    def test_subtick_pulse(self):
        self.step(0,1.)
        self.feed(Y,1.,ms=2)
        out=self.step(0,1.,ms=18)
        self.assertEqual(out.land_event,'requested')
        self.assertEqual(out.glide['vx'],0.)
        for _ in range(60):
            out=self.step(0,1.)
            if out.state=='LAND':break
        self.assertEqual(out.land_event,'landing')
        self.assertTrue(self.f.actor.seeded)
        self.assertEqual(self.f.actor.k,1)

    def test_turn_timeout_never_lands_late(self):
        self.step(Y,1.,(4.,-4.))
        events=[]
        for _ in range(510):
            out=self.step(Y,1.,(4.,-4.))
            if out.land_event:events.append(out.land_event)
            self.assertEqual(out.state,'GLIDE')
            self.assertEqual(out.glide['vx'],0.)
        self.assertEqual(events,['timeout'])
        for _ in range(70):self.step()
        self.assertEqual(self.f.state,'GLIDE')
        self.assertEqual(self.step(Y).state,'LAND')

    def test_combo_not_y(self):
        self.step(FLIP)
        self.assertIsNone(self.step(Y).land_event)
        self.assertIsNone(self.f.land_since)

    def test_rise_press(self):
        self.f.enter('RISE',None)
        self.assertEqual(self.step(Y).land_event,'requested')
        for _ in range(62):out=self.step(0,1.)
        self.assertEqual(out.state,'GLIDE')
        self.assertTrue(out.glide['pending'])
        self.assertEqual(out.glide['vx'],0.)

    def test_held_y_4070(self):
        # 4070's last Y stayed high 4.481s. Synthetic speeds, not recorded IMU.
        self.step()
        results=[]
        for i in range(224):
            out=self.step(Y,wheels=(2.,2.) if i<40 else (0.,0.))
            if out.land_event:results.append(out.land_event)
            if out.state=='LAND':break
        self.assertEqual(results,['requested','landing'])
        self.assertEqual(out.quiet,0)

    def test_stop_priority(self):
        self.step(Y)
        with self.assertRaisesRegex(ValueError,'X'):self.feed(X|Y)

    def test_regressions(self):
        self.assertEqual(faults(),9)
        for name,n in [('flat',608),('flip',527)]:print(replay(self.nets,name,n))

    def test_hold(self):
        # 2026-12-31: the hardware-candidate build accepts scope 'fsm' only.
        # 'pose' stays HOLD (and the test stays independent of libfsm_ort.so).
        validate(base/'field')
        with self.assertRaisesRegex(RuntimeError,'HOLD'):require_motion_release(base/'field','pose')

if __name__=='__main__':unittest.main(verbosity=2)
