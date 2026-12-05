import numpy as np
from gap_follow.core import GapFollowConfig
from gap_follow.unified_controller import UnifiedController as HoldDirectionController

def config():return GapFollowConfig(use_widest_gap_fallback=True,hold_gap_direction=True,use_disparity=False,use_pp_steer=False,median_window=1,max_fill_gap=0,gap_threshold=1.6,min_gap_width=.31,max_steering_angle_deg=20)
def scans():
 a=np.linspace(-np.pi/2,np.pi/2,721);right=np.full(len(a),.8);right[abs(a+.4)<.06]=2.
 lost=np.full(len(a),.8);lost[abs(a-.3)<.05]=.95
 return a,right,lost

def compute(ctl,a,r):return ctl.compute(r,a[0],a[1]-a[0],config())

def test_candidate_loss_holds_prior_right_target_instead_of_left_farthest():
 a,right,lost=scans();ctl=HoldDirectionController()
 st,_,d=compute(ctl,a,right);assert st<0 and d.get('fallback_candidate')
 held,speed,d=compute(ctl,a,lost)
 assert held==st and d['alpha']<0 and d['held_direction']
 assert speed==config().min_speed and not d['ok']

def test_current_close_front_stop_is_preserved_while_holding():
 a,right,lost=scans();ctl=HoldDirectionController();compute(ctl,a,right)
 lost[abs(a)<.2]=.2
 st,speed,d=compute(ctl,a,lost)
 assert st<0 and speed==0 and d['held_direction']

def test_scan_dropout_stops_and_forgets_held_direction():
 a,right,lost=scans();ctl=HoldDirectionController();compute(ctl,a,right)
 _,speed,_=compute(ctl,a,np.zeros(len(a)))
 assert speed==0 and ctl.last_supported is None
 st,_,d=compute(ctl,a,lost)
 assert st>0 and not d.get('held_direction')

def test_reappearing_opposite_candidate_can_be_selected():
 a,right,lost=scans();ctl=HoldDirectionController();compute(ctl,a,right);compute(ctl,a,lost)
 left=np.full(len(a),.8);left[abs(a-.4)<.06]=2.
 st,_,d=compute(ctl,a,left)
 assert st>0 and d.get('fallback_candidate') and not d.get('held_direction')
