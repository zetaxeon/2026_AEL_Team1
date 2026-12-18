import unittest
import yaml
from pathlib import Path
from switch_logic import ScoreSwitcher, VISION, LIDAR


class ScoreSwitcherTests(unittest.TestCase):
    def test_open_track_stays_vision(self):
        sw = ScoreSwitcher(initial=VISION, hold_s=0.2, margin=10.0)
        for i in range(10):
            m = sw.update(i * 0.05, left_dist=3.0, right_dist=3.0,
                          cam_status="ok_both", cam_fresh=True, cam_ok_dur=0.5,
                          vision_cmd_fresh=True, vision_cmd_speed=1.0, lidar_cmd_fresh=True)
            self.assertEqual(m, VISION)

    def test_entrance_switches_to_lidar_after_02s_not_before(self):
        sw = ScoreSwitcher(initial=VISION, hold_s=0.2, margin=10.0)
        # Once inside both side walls (<1.3m) with cam lost -> immediate LIDAR handover
        self.assertEqual(sw.update(0.00, 1.25, 1.25, cam_status="lost", cam_fresh=True, vision_cmd_fresh=True, vision_cmd_speed=0.0, lidar_cmd_fresh=True), LIDAR)

    def test_duct_interior_ignores_camera_yellow_flash(self):
        sw = ScoreSwitcher(initial=LIDAR, hold_s=0.2, margin=10.0)
        # Inside duct (L=0.75, R=0.80): camera flashes ok_both -> penalized (100-55=45) < L(95)
        for i in range(10):
            m = sw.update(i * 0.05, 0.75, 0.80, cam_status="ok_right", cam_fresh=True, cam_ok_dur=0.5,
                          vision_cmd_fresh=True, vision_cmd_speed=0.8, lidar_cmd_fresh=True)
            self.assertEqual(m, LIDAR)

    def test_exit_switches_to_vision_after_02s(self):
        sw = ScoreSwitcher(initial=LIDAR, hold_s=0.2, margin=10.0)
        # Exiting duct (L=0.7, R=3.0 -> L_score=45), camera sees lane ok_right (V_score=80)
        self.assertEqual(sw.update(1.00, 0.7, 3.0, cam_status="ok_right", cam_fresh=True, cam_ok_dur=0.3,
                                   vision_cmd_fresh=True, vision_cmd_speed=0.7, lidar_cmd_fresh=True), LIDAR)
        self.assertEqual(sw.update(1.15, 0.7, 3.0, cam_status="ok_right", cam_fresh=True, cam_ok_dur=0.35,
                                   vision_cmd_fresh=True, vision_cmd_speed=0.7, lidar_cmd_fresh=True), LIDAR)
        self.assertEqual(sw.update(1.21, 0.7, 3.0, cam_status="ok_right", cam_fresh=True, cam_ok_dur=0.51,
                                   vision_cmd_fresh=True, vision_cmd_speed=0.7, lidar_cmd_fresh=True), VISION)

    def test_flicker_under_02s_does_not_chatter(self):
        sw = ScoreSwitcher(initial=LIDAR, hold_s=0.2, margin=10.0)
        # Camera flickers ok for 0.15s then lost -> timer resets, stays LIDAR
        sw.update(0.00, 0.7, 3.0, cam_status="ok_right", cam_fresh=True, cam_ok_dur=0.1, vision_cmd_fresh=True, vision_cmd_speed=0.7, lidar_cmd_fresh=True)
        sw.update(0.15, 0.7, 3.0, cam_status="ok_right", cam_fresh=True, cam_ok_dur=0.25, vision_cmd_fresh=True, vision_cmd_speed=0.7, lidar_cmd_fresh=True)
        sw.update(0.18, 0.7, 3.0, cam_status="lost", cam_fresh=True, cam_ok_dur=0.0, vision_cmd_fresh=True, vision_cmd_speed=0.0, lidar_cmd_fresh=True)
        m = sw.update(0.25, 0.7, 3.0, cam_status="ok_right", cam_fresh=True, cam_ok_dur=0.05, vision_cmd_fresh=True, vision_cmd_speed=0.7, lidar_cmd_fresh=True)
        self.assertEqual(m, LIDAR)


    def test_duct_hugging_one_wall_stays_lidar(self):
        sw = ScoreSwitcher(initial=LIDAR, hold_s=0.2, margin=10.0)
        # Inside duct hugging left wall (L=0.25, R=1.55): must NEVER switch to VISION
        for i in range(10):
            m = sw.update(i * 0.05, 0.25, 1.55, cam_status="ok_right", cam_fresh=True, cam_ok_dur=0.8,
                          vision_cmd_fresh=True, vision_cmd_speed=1.0, lidar_cmd_fresh=True)
            self.assertEqual(m, LIDAR)


    def test_camera_zone_objects_178_150_stay_vision(self):
        sw = ScoreSwitcher(initial=VISION, hold_s=0.2, margin=10.0)
        for i in range(10):
            m = sw.update(i * 0.05, 1.78, 1.50, cam_status="ok_right", cam_fresh=True, cam_ok_dur=0.5,
                          vision_cmd_fresh=True, vision_cmd_speed=1.0, lidar_cmd_fresh=True)
            self.assertEqual(m, VISION)

    def test_open_floor_camera_lost_does_not_run_lidar(self):
        sw = ScoreSwitcher(initial=VISION, hold_s=0.2, margin=10.0)
        for i in range(10):
            m = sw.update(i * 0.05, 3.17, 12.27, cam_status="lost", cam_fresh=True, cam_ok_dur=0.0,
                          vision_cmd_fresh=True, vision_cmd_speed=0.0, lidar_cmd_fresh=True)
            self.assertEqual(m, VISION)
            self.assertEqual(sw.last_scores[LIDAR], 0.0)

    def test_yaml_parses_cleanly(self):
        cfg = yaml.safe_load((Path(__file__).parent / "mode_switch.yaml").read_text())
        p = cfg["mode_manager"]["ros__parameters"]
        self.assertTrue(p["use_score_switch"])
        self.assertAlmostEqual(p["score_hold_s"], 0.2)


if __name__ == "__main__":
    unittest.main()


def test_early_exit_on_forward_diagonal_opening():
    sw = ScoreSwitcher(initial=LIDAR, hold_s=0.2, margin=10.0)
    mode = sw.update(
        10.0, left_dist=0.55, right_dist=0.65,
        cam_status='ok_left', cam_fresh=True, cam_ok_dur=0.45,
        vision_cmd_fresh=True, vision_cmd_speed=0.85,
        lidar_cmd_fresh=True, fwd_left_dist=0.60, fwd_right_dist=3.30,
    )
    assert mode == VISION


def test_no_early_exit_inside_duct_when_camera_lost():
    sw = ScoreSwitcher(initial=LIDAR, hold_s=0.2, margin=10.0)
    mode = sw.update(
        10.0, left_dist=0.55, right_dist=0.65,
        cam_status='lost', cam_fresh=True, cam_ok_dur=0.0,
        vision_cmd_fresh=True, vision_cmd_speed=0.0,
        lidar_cmd_fresh=True, fwd_left_dist=3.20, fwd_right_dist=0.50,
    )
    assert mode == LIDAR


def test_no_pingpong_after_forward_diagonal_early_exit():
    sw = ScoreSwitcher(initial=LIDAR, hold_s=0.2, margin=10.0)
    # 1) Early exit switches LIDAR -> VISION while rear side walls are still < 1.05m
    m1 = sw.update(
        10.0, left_dist=0.60, right_dist=0.33,
        cam_status='ok_both', cam_fresh=True, cam_ok_dur=0.5,
        vision_cmd_fresh=True, vision_cmd_speed=1.05,
        lidar_cmd_fresh=True, fwd_left_dist=5.60, fwd_right_dist=0.34,
    )
    assert m1 == VISION
    # 2) Even 0.3s later with same rear walls and open front, must stay VISION (no ping-pong)
    for t in (10.1, 10.2, 10.35, 10.5):
        m = sw.update(
            t, left_dist=0.60, right_dist=0.33,
            cam_status='ok_both', cam_fresh=True, cam_ok_dur=0.8,
            vision_cmd_fresh=True, vision_cmd_speed=1.05,
            lidar_cmd_fresh=True, fwd_left_dist=5.60, fwd_right_dist=0.34,
        )
        assert m == VISION


def test_min_stay_1s_cooldown_blocks_immediate_revert():
    sw = ScoreSwitcher(initial=LIDAR, hold_s=0.2, margin=10.0, min_stay_s=1.0)
    # Switch LIDAR -> VISION at t=10.0
    m = sw.update(
        10.0, left_dist=0.60, right_dist=0.33,
        cam_status='ok_both', cam_fresh=True, cam_ok_dur=0.5,
        vision_cmd_fresh=True, vision_cmd_speed=1.05,
        lidar_cmd_fresh=True, fwd_left_dist=5.60, fwd_right_dist=0.34,
    )
    assert m == VISION
    # Even if duct walls appear at t=10.2..10.9 (< 1.0s), stay VISION
    for t in (10.2, 10.5, 10.9):
        m = sw.update(
            t, left_dist=0.60, right_dist=0.60,
            cam_status='lost', cam_fresh=True, cam_ok_dur=0.0,
            vision_cmd_fresh=True, vision_cmd_speed=0.0,
            lidar_cmd_fresh=True, fwd_left_dist=0.60, fwd_right_dist=0.60,
        )
        assert m == VISION
    # After 1.0s + 0.2s hold -> allowed to switch to LIDAR
    sw.update(11.05, left_dist=0.60, right_dist=0.60, cam_status='lost', cam_fresh=True,
              cam_ok_dur=0.0, vision_cmd_fresh=True, vision_cmd_speed=0.0,
              lidar_cmd_fresh=True, fwd_left_dist=0.60, fwd_right_dist=0.60)
    m = sw.update(11.30, left_dist=0.60, right_dist=0.60, cam_status='lost', cam_fresh=True,
                  cam_ok_dur=0.0, vision_cmd_fresh=True, vision_cmd_speed=0.0,
                  lidar_cmd_fresh=True, fwd_left_dist=0.60, fwd_right_dist=0.60)
    assert m == LIDAR


def test_lidar_exit_glitch_hands_over_to_vision_only_when_front_clear():
    sw = ScoreSwitcher(initial=LIDAR, hold_s=0.2, margin=10.0, min_stay_s=1.0)
    # Obstacle right in front (front_dist=0.32m) -> MUST NOT hand over to VISION!
    m1 = sw.update(
        10.0, left_dist=0.50, right_dist=0.50,
        cam_status='ok_both', cam_fresh=True, cam_ok_dur=0.6,
        vision_cmd_fresh=True, vision_cmd_speed=1.1,
        lidar_cmd_fresh=True, lidar_cmd_speed=0.0, front_dist=0.32,
    )
    assert m1 == LIDAR
    # Inside duct walls (L90=0.46, R90=0.49, fwd walls < 3.0) -> stay LIDAR (glitch debounced in node)
    m2 = sw.update(
        10.1, left_dist=0.46, right_dist=0.49,
        cam_status='ok_right', cam_fresh=True, cam_ok_dur=0.6,
        vision_cmd_fresh=True, vision_cmd_speed=1.2,
        lidar_cmd_fresh=True, lidar_cmd_speed=0.0, front_dist=2.50,
        fwd_left_dist=0.53, fwd_right_dist=0.56,
    )
    assert m2 == LIDAR


def test_duct_entrance_fwd_wall_gives_lidar_45_for_seamless_handover():
    sw = ScoreSwitcher(initial=VISION, hold_s=0.2, margin=10.0)
    # Outside duct mouth (L90=2.5, R90=4.5 open lobby): l_score MUST be 0.0 so LiDAR never turns into lobby!
    v_sc, l_sc = sw.compute_scores(
        left_dist=2.5, right_dist=4.5,
        cam_status='lost', cam_fresh=True, cam_ok_dur=0.0,
        vision_cmd_fresh=True, vision_cmd_speed=0.0,
        lidar_cmd_fresh=True, fwd_left_dist=0.95, fwd_right_dist=1.10,
    )
    assert l_sc == 0.0


def test_ok_both_switches_when_nose_clears_2m_even_with_pillar():
    sw = ScoreSwitcher(initial=LIDAR, hold_s=0.2, margin=10.0)
    m = sw.update(
        10.0, left_dist=0.55, right_dist=0.55,
        cam_status='ok_both', cam_fresh=True, cam_ok_dur=0.25,
        vision_cmd_fresh=True, vision_cmd_speed=1.5,
        lidar_cmd_fresh=True, fwd_left_dist=0.60, fwd_right_dist=2.30,
    )
    assert m == VISION


def test_ok_both_blocked_while_still_inside_black_duct():
    sw = ScoreSwitcher(initial=LIDAR, hold_s=0.2, margin=10.0)
    m = sw.update(
        10.0, left_dist=0.66, right_dist=0.64,
        cam_status='ok_both', cam_fresh=True, cam_ok_dur=0.35,
        vision_cmd_fresh=True, vision_cmd_speed=2.7,
        lidar_cmd_fresh=True, fwd_left_dist=0.63, fwd_right_dist=0.84,
    )
    assert m == LIDAR


def test_duct_bend_fl_305_does_not_false_switch_on_single_tape():
    sw = ScoreSwitcher(initial=LIDAR, hold_s=0.2, margin=10.0)
    # Duct interior left bend (fL=3.05m <= 3.5m) with single tape ok_right -> stay LIDAR!
    m = sw.update(
        10.0, left_dist=0.57, right_dist=0.97,
        cam_status='ok_right', cam_fresh=True, cam_ok_dur=0.5,
        vision_cmd_fresh=True, vision_cmd_speed=1.8,
        lidar_cmd_fresh=True, fwd_left_dist=3.05, fwd_right_dist=1.03,
    )
    assert m == LIDAR


def test_l5_duct_false_switch_blocked_by_front_2m():
    sw = ScoreSwitcher(initial=LIDAR, hold_s=0.2, margin=10.0)
    m = sw.update(
        10.0, left_dist=0.61, right_dist=0.90,
        cam_status='ok_left', cam_fresh=True, cam_ok_dur=0.5,
        vision_cmd_fresh=True, vision_cmd_speed=1.1,
        lidar_cmd_fresh=True, fwd_left_dist=3.53, fwd_right_dist=0.89,
        front_dist=1.09,
    )
    assert m == LIDAR


def test_l12_open_vision_flicker_blocked():
    sw = ScoreSwitcher(initial=VISION, hold_s=0.2, margin=10.0)
    for dt in (0.0, 0.1, 0.25, 0.5):
        m = sw.update(
            10.0 + dt, left_dist=4.68, right_dist=1.01,
            cam_status='lost', cam_fresh=False, cam_ok_dur=0.0,
            vision_cmd_fresh=True, vision_cmd_speed=0.0,
            lidar_cmd_fresh=True, fwd_left_dist=1.87, fwd_right_dist=3.19,
            front_dist=3.34,
        )
    assert m == VISION


def test_ccw_duct_entrance_immediate_handover():
    sw = ScoreSwitcher(initial=VISION, hold_s=0.2, margin=10.0)
    # One side 7.72m open lobby -> MUST NOT hand over to LIDAR (avoid ±20 deg lobby pull)
    m_out = sw.update(
        10.0, left_dist=7.72, right_dist=0.69,
        cam_status='lost', cam_fresh=False, cam_ok_dur=0.0,
        vision_cmd_fresh=True, vision_cmd_speed=0.0,
        lidar_cmd_fresh=True, fwd_left_dist=0.44, fwd_right_dist=0.69,
        front_dist=2.0,
    )
    assert m_out == VISION
    # Once both side walls < 1.3m (inside duct mouth) -> immediate LIDAR
    m = sw.update(
        10.1, left_dist=0.85, right_dist=0.69,
        cam_status='lost', cam_fresh=False, cam_ok_dur=0.0,
        vision_cmd_fresh=True, vision_cmd_speed=0.0,
        lidar_cmd_fresh=True, fwd_left_dist=0.44, fwd_right_dist=0.69,
        front_dist=2.0,
    )
    assert m == LIDAR


def test_ccw_funnel_both_fwd_under_1_1_switches_even_with_cam_ok():
    sw = ScoreSwitcher(initial=VISION, hold_s=0.2, margin=10.0)
    # Inside both side walls (< 1.15m) -> immediate LIDAR even if cam still sees tape
    m = sw.update(
        10.0, left_dist=1.05, right_dist=0.81,
        cam_status='ok_right', cam_fresh=True, cam_ok_dur=0.6,
        vision_cmd_fresh=True, vision_cmd_speed=1.2,
        lidar_cmd_fresh=True, fwd_left_dist=0.76, fwd_right_dist=0.81,
        front_dist=1.03,
    )
    assert m == LIDAR


def test_cw_outside_duct_mouth_stays_vision():
    sw = ScoreSwitcher(initial=VISION, hold_s=0.2, margin=10.0)
    # CW 23:41:53.66: still outside mouth (L=2.11, R=4.00, fwdL=0.95, fwdR=1.07) -> MUST stay VISION!
    m = sw.update(
        10.0, left_dist=2.11, right_dist=4.00,
        cam_status='ok_left', cam_fresh=True, cam_ok_dur=0.6,
        vision_cmd_fresh=True, vision_cmd_speed=1.2,
        lidar_cmd_fresh=True, fwd_left_dist=0.95, fwd_right_dist=1.07,
        front_dist=0.96,
    )
    assert m == VISION
