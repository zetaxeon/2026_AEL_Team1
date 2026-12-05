import hashlib
import json
import math
from pathlib import Path
import sys
import unittest
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/gap_follow'))
from gap_follow.core import GapFollowConfig
from gap_follow.field_runtime import FieldRuntime,FieldSettings


class PlannerDouble:
    def __init__(self,steer=.3,speed=4.):self.steer=steer;self.speed=speed;self.calls=[];self.resets=0
    def reset(self):self.resets+=1
    def compute(self,*args,**kwargs):
        self.calls.append(kwargs)
        return self.steer,self.speed,{'guard':'ok','guard_free':3.}


class FieldRuntimeTests(unittest.TestCase):
    def setUp(self):
        self.runtime=FieldRuntime(GapFollowConfig(max_steering_angle_deg=20.,max_steer_rate_deg=110.))
        self.double=PlannerDouble();self.runtime.controller=self.double
        self.ranges=np.full(541,4.)

    def feedback(self,now,rb=True,lb=False,angle=0.):
        r=self.runtime
        r.update_odom(-.5,now)
        r.update_servo(r.settings.servo_offset+r.settings.servo_gain*angle,now)
        r.update_joy([0,0,0,0,int(lb),int(rb)],now)

    def arm(self,now=1.,angle=0.):
        self.feedback(now,rb=False,angle=angle);self.feedback(now,angle=angle)

    def scan(self,now=1.,stamp=None):
        return self.runtime.process(self.ranges,-3*math.pi/4,3*math.pi/2/540,now if stamp is None else stamp,now)

    def test_frozen_planner_bytes(self):
        m=json.loads((ROOT/'FROZEN_PLANNER.json').read_text())
        for name,sha in m['source_hashes'].items():
            self.assertEqual(hashlib.sha256((ROOT/'src/gap_follow/gap_follow'/name).read_bytes()).hexdigest(),sha)

    def test_startup_rb_held_does_not_arm(self):
        self.feedback(1.)
        self.assertEqual(self.scan()[1],0.)
        self.assertEqual(len(self.double.calls),0)

    def test_missing_feedback_does_not_move(self):
        self.runtime.update_joy([0]*6,1.);self.runtime.update_joy([0,0,0,0,0,1],1.)
        self.assertEqual(self.scan()[2]['status'],'no_odom')

    def test_feedback_conversion_and_first_ramp(self):
        self.arm(angle=.1);steer,speed,status=self.scan()
        self.assertAlmostEqual(self.double.calls[-1]['current_speed'],.65)
        self.assertAlmostEqual(self.double.calls[-1]['current_steer'],.1)
        self.assertAlmostEqual(speed,.015)
        self.assertLessEqual(abs(steer-.1),math.radians(110)*.05+1e-9)

    def test_lb_overrides_rb_and_resets_ramp(self):
        self.arm();self.scan();self.feedback(1.05,lb=True)
        self.assertEqual(self.runtime.watchdog(1.05)[2]['status'],'manual_override')
        self.assertEqual(self.runtime.previous_speed,0.)
        self.feedback(1.10);self.assertAlmostEqual(self.scan(1.10)[1],.03)

    def test_release_and_rearm_starts_slow(self):
        self.arm();self.scan();self.feedback(1.05,rb=False)
        self.assertEqual(self.runtime.watchdog(1.05)[1],0.)
        self.scan(1.05);self.feedback(1.10)
        self.assertAlmostEqual(self.scan(1.10)[1],.015)

    def test_scan_timeout(self):
        self.arm();self.scan();self.feedback(1.4)
        self.assertEqual(self.runtime.watchdog(1.4)[2]['status'],'scan_stale')

    def test_odom_timeout_with_fresh_joy_servo(self):
        self.arm();self.scan();self.runtime.update_joy([0,0,0,0,0,1],1.4)
        self.runtime.update_servo(.4419,1.4)
        self.assertEqual(self.scan(1.4)[1],0.)
        self.assertEqual(self.runtime.watchdog(1.4)[2]['status'],'odom_stale_or_invalid')

    def test_invalid_feedback(self):
        self.arm();self.runtime.update_servo(float('nan'),1.)
        self.assertEqual(self.scan()[1],0.)
        self.assertEqual(len(self.double.calls),0)
        self.arm(1.05);self.runtime.update_odom(1.7e308,1.05)
        self.assertEqual(self.scan(1.05)[2]['status'],'invalid_speed_estimate')

    def test_impossible_steering_estimate_stops(self):
        self.arm(angle=math.radians(28))
        self.assertEqual(self.scan()[2]['status'],'invalid_servo_estimate')

    def test_scan_time_reversal(self):
        self.arm();self.scan()
        self.assertEqual(self.scan(stamp=.9)[2]['status'],'scan_time_discontinuity')

    def test_nonfinite_planner_output_stops(self):
        self.arm();self.double.speed=float('nan')
        self.assertEqual(self.scan()[2]['status'],'nonfinite_planner_output')

    def test_stop_request_is_not_delayed_by_ramp(self):
        self.arm();self.scan();self.double.speed=0.;self.feedback(1.05)
        self.assertEqual(self.scan(1.05)[1],0.)

    def test_profile_caps_and_corner_hysteresis(self):
        self.runtime=FieldRuntime(GapFollowConfig(),settings=FieldSettings(autonomy_speed_cap=3.5,corner_speed_cap=1.8))
        self.runtime.controller=self.double
        self.arm(angle=math.radians(4));self.runtime.previous_speed=3.
        self.assertEqual(self.scan()[1],1.8)
        self.assertTrue(self.runtime.corner_active)
        for now in [1.05,1.10,1.15,1.20,1.25]:
            self.feedback(now,angle=0.);self.scan(now)
        self.assertFalse(self.runtime.corner_active)

    def test_first_profile_never_exceeds_one(self):
        self.arm();self.runtime.previous_speed=3.
        self.assertEqual(self.scan()[1],1.)

    def test_invalid_setting_rejected(self):
        for values in ({'autonomy_speed_cap':4.},{'corner_speed_cap':2.},{'servo_gain':0.},{'acceleration':float('nan')}):
            with self.assertRaises(ValueError):FieldSettings(**values).validate()

    def test_real_planner_with_empty_scan_stops(self):
        self.runtime=FieldRuntime(GapFollowConfig());self.arm();self.ranges=np.zeros(541)
        self.assertEqual(self.scan()[1],0.)


if __name__=='__main__':unittest.main()
