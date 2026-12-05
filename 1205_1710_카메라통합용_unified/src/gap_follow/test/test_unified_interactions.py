import numpy as np
from gap_follow.core import GapFollowConfig
from gap_follow.unified_controller import UnifiedController

def setup():
 a=np.linspace(-np.pi/2,np.pi/2,721)
 cfg=GapFollowConfig(use_gap_stability=True,use_widest_gap_fallback=True,hold_gap_direction=True,use_disparity=False,use_pp_steer=False,median_window=1,max_fill_gap=0,gap_threshold=1.6,min_gap_width=.31,max_steering_angle_deg=20)
 return UnifiedController(),cfg,a

def calc(c,cfg,a,r):return c.compute(r,a[0],a[1]-a[0],cfg,dt=.05)

def test_valid_to_narrow_to_missing_uses_single_history_and_keeps_speed_class():
 c,cfg,a=setup();wide=np.full(len(a),.8);wide[abs(a+.5)<.13]=2.5
 st,_,d=calc(c,cfg,a,wide);assert d['ok'] and st<0
 narrow=np.full(len(a),.8);narrow[abs(a+.5)<.05]=2.
 st,sp,d=calc(c,cfg,a,narrow)
 assert not d['ok'] and d['fallback_candidate'] and st<0 and sp==cfg.min_speed
 assert c.tracker.bounds is not None
 last=st
 st,sp,d=calc(c,cfg,a,np.full(len(a),.8))
 assert st==last and d['held_direction'] and sp==cfg.min_speed

def test_returning_valid_opposite_route_is_not_blocked_by_old_narrow_route():
 c,cfg,a=setup();right=np.full(len(a),.8);right[abs(a+.5)<.05]=2.
 calc(c,cfg,a,right)
 left=np.full(len(a),.8);left[abs(a-.5)<.14]=2.5
 st,_,d=calc(c,cfg,a,left)
 assert d['ok'] and d['gap'] and 'fallback_candidate' not in d and st>0

def test_reset_clears_tracker_and_direction_memory():
 c,cfg,a=setup();r=np.full(len(a),.8);r[abs(a+.5)<.14]=2.5
 calc(c,cfg,a,r);assert c.last_supported is not None
 c.reset();assert c.last_supported is None and c.tracker.target is None and c.tracker.bounds is None

def test_old_baseline_mode_keeps_new_features_disabled_by_default():
 cfg=GapFollowConfig()
 assert not cfg.use_gap_stability and not cfg.use_widest_gap_fallback and not cfg.hold_gap_direction
