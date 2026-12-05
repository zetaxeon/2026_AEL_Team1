"""Stateful corner controller contracts, mirrored geometry and observed obstacles."""
import sys
from pathlib import Path
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'sim_tools'))
from gap_follow.core import GapFollowConfig, compute_drive
from gap_follow.corner_entry import DriveController, corner_direction, rollout_clearance, entry_clearance, scan_points
from eval_corner_entry import corridor, raycast, rectangle, body_clearance


@pytest.mark.parametrize('n,fov',[(1080,4.7),(1515,2*np.pi)])
@pytest.mark.parametrize('direction',[1,-1])
@pytest.mark.parametrize('width',[0.8,1.0])
def test_corner_seen_early_and_prepares_outside(n,fov,direction,width):
    cfg=GapFollowConfig(use_corner_entry=True,use_front_block=True,use_steer_rate_limit=False)
    ang=np.linspace(-fov/2,fov/2,n)
    scan=raycast(corridor(width,width,direction),[1.9,0,0],ang,cfg.lidar_offset_x)
    ctl=DriveController()
    for _ in range(cfg.corner_confirm_scans):
        steer,speed,dbg=ctl.compute(scan,ang[0],ang[1]-ang[0],cfg)
    assert ctl.phase=='PREPARE'
    assert ctl.direction==direction
    assert dbg['front']>cfg.corner_turn_distance
    assert steer*direction<0  # move to the outside, not toward the inside wall
    assert 0<speed<=cfg.corner_entry_speed
    assert abs(steer)<=np.deg2rad(18)


@pytest.mark.parametrize('direction',[1,-1])
def test_turn_commitment_survives_single_missing_corner_detection(direction):
    cfg=GapFollowConfig(use_corner_entry=True,use_front_block=True,use_steer_rate_limit=False)
    ang=np.linspace(-2.35,2.35,1080)
    ctl=DriveController();ctl.phase='TURN';ctl.direction=direction
    scan=raycast(corridor(1.2,1.2,direction),[2.9,-direction*.15,0],ang,cfg.lidar_offset_x)
    st,sp,dbg=ctl.compute(scan,ang[0],ang[1]-ang[0],cfg)
    assert ctl.phase=='TURN'
    assert st*direction==pytest.approx(np.deg2rad(18))


def test_full_scan_loss_stops_even_during_committed_turn():
    cfg=GapFollowConfig(use_corner_entry=True)
    ctl=DriveController();ctl.phase='TURN';ctl.direction=1
    st,sp,dbg=ctl.compute(np.zeros(1080),-2.35,4.7/1079,cfg)
    assert sp==0


def test_straight_corridor_does_not_trigger_corner():
    cfg=GapFollowConfig(use_corner_entry=True,use_steer_rate_limit=False)
    ang=np.linspace(-2.35,2.35,1080)
    walls=np.array([[-4,-.5,10,-.5],[-4,.5,10,.5]])
    scan=raycast(walls,[0,0,0],ang,cfg.lidar_offset_x)
    ctl=DriveController()
    for _ in range(20):
        st,sp,dbg=ctl.compute(scan,ang[0],ang[1]-ang[0],cfg)
    assert ctl.phase=='FOLLOW'
    assert abs(st)<np.deg2rad(1)


def test_disabled_wrapper_matches_stateless_core():
    cfg=GapFollowConfig(use_corner_entry=False,use_steer_rate_limit=False)
    ang=np.linspace(-2.35,2.35,1080)
    scan=raycast(corridor(1,1,1),[2.5,0,0],ang,cfg.lidar_offset_x)
    a,b,_=compute_drive(scan,ang[0],ang[1]-ang[0],cfg)
    x,y,_=DriveController().compute(scan,ang[0],ang[1]-ang[0],cfg)
    assert (x,y)==pytest.approx((a,b))


def test_rollout_checks_front_corner_and_rear_sweep():
    cfg=GapFollowConfig()
    assert rollout_clearance(np.array([[.39,.15]]),0,.8,cfg)==0
    assert rollout_clearance(np.array([[-.13,-.15]]),np.deg2rad(18),.8,cfg)==0
    assert rollout_clearance(np.array([[3,3]]),np.deg2rad(18),.8,cfg)>.5


def test_independent_collision_check_catches_segment_crossing_without_corner_inside():
    cfg=GapFollowConfig()
    poly=rectangle([0,0,0],cfg)
    assert body_clearance(poly,np.array([[.1,-1,.1,1]]))==0
    assert body_clearance(poly,np.array([[.7,-1,.7,1]]))==pytest.approx(.3)


@pytest.mark.parametrize('field,value',[('max_steering_angle_deg',0),('corner_path_margin',-.01),
                                       ('corner_entry_speed',np.nan),('corner_confirm_scans',0),
                                       ('corner_turn_delay_min',.4),('corner_turn_delay_max',-.1),
                                       ('corner_speed_uncertainty',.9),('corner_open_quantile',1.0),
                                       ('corner_open_quantile',np.nan)])
def test_reject_invalid_corner_parameters(field,value):
    with pytest.raises(ValueError):
        GapFollowConfig(**{field:value}).validate()


@pytest.mark.parametrize('side',[1,-1])
@pytest.mark.parametrize('distance',[1.2,1.8,2.5])
def test_wall_attached_box_is_not_a_corner(side,distance):
    cfg=GapFollowConfig(use_corner_entry=True,use_front_block=True)
    angles=np.linspace(-2.35,2.35,1080)
    ywall=side*.6;yface=side*.12
    walls=np.array([[-4,-.6,12,-.6],[-4,.6,12,.6],
                    [distance,ywall,distance,yface],
                    [distance,yface,distance+.4,yface],
                    [distance+.4,yface,distance+.4,ywall]])
    scan=raycast(walls,[0,0,0],angles,cfg.lidar_offset_x)
    ctl=DriveController()
    for _ in range(8):
        st,sp,dbg=ctl.compute(scan,angles[0],angles[1]-angles[0],cfg)
    assert ctl.phase=='FOLLOW'


def test_zero_latency_forecast_matches_constant_arc():
    cfg=GapFollowConfig(corner_turn_delay_min=0,corner_turn_delay_max=0)
    points=np.array([[1.7,.2],[.7,-.5],[1.5,1.5]])
    steer=np.deg2rad(18)
    length=cfg.wheelbase/np.tan(steer)*np.pi/2
    assert entry_clearance(points,0,.3,steer,cfg)==pytest.approx(
        rollout_clearance(points,steer,length,cfg))


def test_latency_forecast_includes_body_sweep_before_steering_response():
    cfg=GapFollowConfig()
    speed=.3
    shift=speed*cfg.corner_speed_uncertainty*cfg.corner_turn_delay_max
    point=np.array([[cfg.car_front+shift-.005,-cfg.car_width/2+.005]])
    assert entry_clearance(point,0,speed,np.deg2rad(18),cfg)==0


def test_observed_obstacle_still_stops_committed_turn():
    cfg=GapFollowConfig(use_corner_entry=True,use_front_block=True)
    angles=np.linspace(-2.35,2.35,1080)
    scan=raycast(corridor(.8,.8,1),[4.0,0,0],angles,cfg.lidar_offset_x)
    ctl=DriveController();ctl.phase='TURN';ctl.direction=1
    _,speed,dbg=ctl.compute(scan,angles[0],angles[1]-angles[0],cfg)
    assert cfg.corner_path_margin==.04
    assert speed==0
    assert dbg['corner_blocked']


@pytest.mark.parametrize('xpos',[1.9,2.05,2.2])
@pytest.mark.parametrize('n,fov',[(1080,4.7),(1515,2*np.pi)])
@pytest.mark.parametrize('direction',[1,-1])
def test_narrow_exit_detection_remains_continuous_during_approach(xpos,n,fov,direction):
    cfg=GapFollowConfig(use_corner_entry=True,use_front_block=True)
    a=np.linspace(-fov/2,fov/2,n)
    scan=raycast(corridor(.8,.8,direction),[xpos,0,0],a,cfg.lidar_offset_x)
    _,_,dbg=compute_drive(scan,a[0],a[1]-a[0],cfg)
    r,angles,_=scan_points(dbg,a[0],a[1]-a[0],cfg)
    assert corner_direction(r,angles,dbg['front'],cfg)==direction


@pytest.mark.parametrize('direction',[1,-1])
def test_observed_exit_releases_turn_even_when_command_yaw_underestimates_motion(direction):
    cfg=GapFollowConfig(use_corner_entry=True,use_front_block=True,use_steer_rate_limit=False)
    angles=np.linspace(-2.35,2.35,1080)
    scan=raycast(corridor(1.2,1.2,direction),[3.9,direction*1.5,direction*np.pi/2],
                 angles,cfg.lidar_offset_x)
    ctl=DriveController();ctl.phase='TURN';ctl.direction=direction;ctl.age=1.0
    for _ in range(cfg.corner_exit_scans):
        steer,speed,dbg=ctl.compute(scan,angles[0],angles[1]-angles[0],cfg)
    assert ctl.turn_yaw<np.deg2rad(55)
    assert ctl.phase=='FOLLOW'
    assert abs(steer)<np.deg2rad(5)
