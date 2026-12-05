import importlib.util,sys,numpy as np
from gap_follow import core as m

def cfg():return m.GapFollowConfig(use_widest_gap_fallback=True,hold_gap_direction=True,use_disparity=False,use_pp_steer=False,median_window=1,max_fill_gap=0,gap_threshold=1.6,min_gap_width=.31,max_steering_angle_deg=20)
def test_wider_shorter_gap_wins_over_farther_narrow_gap():
 a=np.linspace(-np.pi/2,np.pi/2,721);r=np.full(len(a),.8)
 r[abs(a+.4)<.06]=2.;r[abs(a-.2)<.012]=4.
 steer,speed,d=m.compute_drive(r,a[0],a[1]-a[0],cfg())
 assert not d['ok'] and d['fallback'] and d['alpha']<0
 assert .18<d['fallback_width']<.31 and speed==cfg().min_speed
 assert steer<0

def test_no_known_free_candidate_is_not_marked_valid():
 a=np.linspace(-np.pi/2,np.pi/2,721);r=np.full(len(a),.8)
 _,_,d=m.compute_drive(r,a[0],a[1]-a[0],cfg())
 assert not d['ok'] and 'fallback_candidate' not in d

def test_existing_front_stop_is_preserved():
 a=np.linspace(-np.pi/2,np.pi/2,721);r=np.full(len(a),.2);r[abs(a+.4)<.06]=2.
 _,speed,d=m.compute_drive(r,a[0],a[1]-a[0],cfg())
 assert d.get('fallback_candidate') and speed==0

def test_complete_scan_loss_still_stops():
 _,speed,d=m.compute_drive(np.zeros(721),-np.pi/2,np.pi/720,cfg())
 assert speed==0 and not d['ok']
