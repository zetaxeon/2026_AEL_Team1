import sys
from pathlib import Path
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from gap_follow.core import GapFollowConfig, compute_drive
from gap_follow.gap_stability import GapTracker


def setup():
    return GapTracker(), GapFollowConfig(use_gap_stability=True), np.deg2rad(np.arange(-60,61))


def test_small_width_advantage_does_not_flip_route():
    tracker,cfg,a=setup()
    starts=np.array([10,70]);ends=np.array([50,110])
    assert tracker.select(starts,ends,np.array([1.,.9]),a,cfg,.05)==(10,50)
    tracker.target_index(30,(10,50),a,cfg,.05)
    for _ in range(8):
        assert tracker.select(starts,ends,np.array([1.,1.2]),a,cfg,.05)==(10,50)


def test_large_advantage_requires_confirmation():
    tracker,cfg,a=setup();starts=np.array([10,70]);ends=np.array([50,110])
    tracker.select(starts,ends,np.array([1.,.9]),a,cfg,.05)
    tracker.target_index(30,(10,50),a,cfg,.05)
    for _ in range(3):assert tracker.select(starts,ends,np.array([1.,1.5]),a,cfg,.05)==(10,50)
    assert tracker.select(starts,ends,np.array([1.,1.5]),a,cfg,.05)==(70,110)


def test_disappearing_route_switches_without_waiting():
    tracker,cfg,a=setup()
    tracker.select(np.array([10]),np.array([50]),np.array([1.]),a,cfg,.05)
    tracker.target_index(30,(10,50),a,cfg,.05)
    assert tracker.select(np.array([70]),np.array([110]),np.array([.8]),a,cfg,.05)==(70,110)
    index=tracker.target_index(90,(70,110),a,cfg,.05)
    assert 70<=index<110


def test_target_stays_in_current_central_free_band():
    tracker,cfg,a=setup();tracker.target=float(a[30])
    index=tracker.target_index(90,(70,110),a,cfg,.05)
    assert 80<=index<=100
    assert tracker.target==a[index]


def test_no_traversable_gap_discards_stale_direction():
    tracker,cfg,a=setup();tracker.target=-.5;tracker.bounds=(-.7,-.3)
    assert tracker.select(np.array([0]),np.array([20]),np.array([.1]),a,cfg,.05) is None
    assert tracker.target is None and tracker.bounds is None


def test_missing_scan_stops_and_resets_history():
    tracker,cfg,a=setup();tracker.target=.5
    steer,speed,d=compute_drive([],0,.01,cfg,tracker=tracker)
    assert (steer,speed)==(0.,0.) and not d['ok'] and tracker.target is None


@pytest.mark.parametrize('field,value',[('gap_switch_width_ratio',.9),('gap_switch_width_ratio',float('nan')),('gap_switch_hold_s',-1.),('gap_target_tau_s',0.)])
def test_invalid_tracking_parameters_are_rejected(field,value):
    with pytest.raises(ValueError):GapFollowConfig(**{field:value}).validate()


def test_brief_small_reversal_uses_existing_viable_direction():
    tracker,cfg,a=setup()
    tracker.target=np.deg2rad(-7);tracker.bounds=(np.deg2rad(-10),np.deg2rad(10));tracker.turn_sign=-1
    # Old angular interval overlaps a new small positive branch. A similarly
    # wide negative branch is still available; do not create a brief reversal.
    result=tracker.select(np.array([35,61]),np.array([46,81]),np.array([.9,1.1]),a,cfg,.05)
    assert result==(35,46)


def test_only_opposite_route_is_not_delayed_by_reversal_confirmation():
    tracker,cfg,a=setup()
    tracker.target=np.deg2rad(-7);tracker.bounds=(np.deg2rad(-10),np.deg2rad(10));tracker.turn_sign=-1
    assert tracker.select(np.array([61]),np.array([81]),np.array([1.1]),a,cfg,.05)==(61,81)


def test_inadequately_narrow_previous_direction_is_not_retained():
    tracker,cfg,a=setup()
    tracker.target=np.deg2rad(-7);tracker.bounds=(np.deg2rad(-10),np.deg2rad(10));tracker.turn_sign=-1
    assert tracker.select(np.array([35,61]),np.array([46,81]),np.array([.4,1.1]),a,cfg,.05)==(61,81)


@pytest.mark.parametrize('field,value',[('gap_reverse_small_deg',0.),('gap_reverse_confirm_s',.6),('gap_reverse_confirm_s',float('nan'))])
def test_invalid_reversal_parameters_are_rejected(field,value):
    with pytest.raises(ValueError):GapFollowConfig(**{field:value}).validate()


def test_sustained_straight_target_releases_old_turn_and_pending_reversal():
    tracker,cfg,a=setup();tracker.turn_sign=-1;tracker.target=0.
    tracker.reverse_sign=1;tracker.reverse_age=.1
    for _ in range(5):
        tracker.target_index(60,(60,61),a,cfg,.05)
        assert tracker.turn_sign==-1
    tracker.target_index(60,(60,61),a,cfg,.05)
    assert tracker.turn_sign==tracker.reverse_sign==0 and tracker.reverse_age==0.


def test_short_straight_interval_does_not_erase_turn_memory():
    tracker,cfg,a=setup();tracker.turn_sign=-1;tracker.target=0.
    for _ in range(4):tracker.target_index(60,(60,61),a,cfg,.05)
    assert tracker.turn_sign==-1
    tracker.target_index(53,(53,54),a,cfg,.05)  # -7 degrees: turning again
    assert tracker.straight_age==0.
    for _ in range(5):tracker.target_index(60,(60,61),a,cfg,.05)
    assert tracker.turn_sign==-1
    tracker.target_index(60,(60,61),a,cfg,.05)
    assert tracker.turn_sign==0


@pytest.mark.parametrize('index',[54,66])
def test_six_degree_boundary_counts_as_straight(index):
    tracker,cfg,a=setup();tracker.turn_sign=1;tracker.target=a[index]
    for _ in range(6):tracker.target_index(index,(index,index+1),a,cfg,.05)
    assert tracker.turn_sign==0


def test_small_opposite_gap_after_long_straight_has_no_old_corner_delay():
    tracker,cfg,a=setup();tracker.turn_sign=-1;tracker.target=0.
    for _ in range(6):tracker.target_index(60,(60,61),a,cfg,.05)
    tracker.bounds=(np.deg2rad(-10),np.deg2rad(10))
    assert tracker.select(np.array([35,61]),np.array([46,81]),np.array([.9,1.1]),a,cfg,.05)==(61,81)
    assert tracker.reverse_age==0.


@pytest.mark.parametrize('value',[-.1,2.1,float('nan')])
def test_invalid_straight_release_time_is_rejected(value):
    with pytest.raises(ValueError):GapFollowConfig(gap_straight_release_s=value).validate()
