"""ROS-free field adapter. Frozen planner math lives in trajectory_multistage."""
from dataclasses import dataclass
import math
import numpy as np
from .core import limit_steer_rate
from .trajectory_multistage import MultiStageController, MultiStageOptions


@dataclass
class FieldSettings:
    autonomy_speed_cap: float = 1.0
    corner_speed_cap: float = 1.0
    acceleration: float = .3
    speed_feedback_scale: float = 1.3
    feedback_timeout: float = .3
    scan_timeout: float = .3
    joy_timeout: float = .3
    servo_gain: float = -1.2135
    servo_offset: float = .4419

    def validate(self):
        if not all(math.isfinite(v) for v in vars(self).values()):
            raise ValueError('Field settings must be finite')
        if not 0 <= self.autonomy_speed_cap <= 3.5 or not 0 <= self.corner_speed_cap <= 1.8:
            raise ValueError('Field speed caps: common <=3.5, corner <=1.8 m/s')
        if any(v <= 0 for v in (self.acceleration,self.speed_feedback_scale,self.feedback_timeout,
                                self.scan_timeout,self.joy_timeout)) or abs(self.servo_gain)<1e-6:
            raise ValueError('Invalid feedback/ramp settings')
        return self


class FieldRuntime:
    def __init__(self, cfg, options=None, settings=None):
        self.cfg=cfg.validate()
        self.options=options or MultiStageOptions(braking_deceleration=1.5)
        self.settings=(settings or FieldSettings()).validate()
        self.controller=MultiStageController(self.options)
        self.odom=self.servo=self.joy=None
        self.release_seen=False
        self.scan_time=None
        self.prev_stamp=None
        self.previous_speed=0.
        self.previous_steer=None
        self.corner_active=False
        self.corner_release=0.

    def reset_motion(self):
        self.controller.reset()
        self.previous_speed=0.
        self.previous_steer=None
        self.corner_active=False
        self.corner_release=0.

    def stop(self, reason):
        self.reset_motion()
        return 0.,0.,{'status':reason}

    def update_odom(self, value, now):
        self.odom=(value,now)

    def update_servo(self, value, now):
        self.servo=(value,now)

    def update_joy(self, buttons, now):
        valid=len(buttons)>5
        if valid and not buttons[5]:self.release_seen=True
        self.joy=(valid and bool(buttons[5]),valid and bool(buttons[4]),now,valid)

    def _ready(self, now, check_scan=True):
        s=self.settings
        if self.joy is None:return 'no_joy'
        rb,lb,t,valid=self.joy
        if not valid or not 0 <= now-t <= s.joy_timeout:return 'joy_stale_or_invalid'
        if lb:return 'manual_override'
        if not self.release_seen or not rb:return 'rb_released'
        for name,state in (('odom',self.odom),('servo_command',self.servo)):
            if state is None:return 'no_'+name
            value,t=state
            if not math.isfinite(value) or not 0 <= now-t <= s.feedback_timeout:return name+'_stale_or_invalid'
        if check_scan and (self.scan_time is None or not 0 <= now-self.scan_time <= s.scan_timeout):return 'scan_stale'
        return None

    def watchdog(self, now):
        reason=self._ready(now)
        return self.stop(reason) if reason else None

    def process(self, ranges, angle_min, angle_increment, stamp, now, range_min=.15, range_max=5.):
        if not all(math.isfinite(v) for v in (angle_min,angle_increment,stamp,now)) or angle_increment<=0:
            return self.stop('invalid_scan_metadata')
        dt=.05 if self.prev_stamp is None else stamp-self.prev_stamp
        self.prev_stamp=stamp
        self.scan_time=now
        if not 0 < dt <= .3:return self.stop('scan_time_discontinuity')
        dt=min(dt,.2)
        reason=self._ready(now)
        if reason:return self.stop(reason)
        s=self.settings
        speed=abs(self.odom[0])*s.speed_feedback_scale
        if not math.isfinite(speed):return self.stop('invalid_speed_estimate')
        actual_steer=(self.servo[0]-s.servo_offset)/s.servo_gain
        limit=math.radians(min(20.,self.cfg.max_steering_angle_deg))
        if abs(actual_steer)>limit+math.radians(1):return self.stop('invalid_servo_estimate')
        actual_steer=float(np.clip(actual_steer,-limit,limit))
        try:
            steer,wanted,dbg=self.controller.compute(ranges,angle_min,angle_increment,self.cfg,
                dt=dt,current_speed=speed,current_steer=actual_steer,
                range_min=range_min,range_max=range_max)
        except (ValueError,TypeError,IndexError,FloatingPointError) as error:
            return self.stop('planner_error:'+type(error).__name__)
        if not math.isfinite(steer) or not math.isfinite(wanted):return self.stop('nonfinite_planner_output')
        prev=actual_steer if self.previous_steer is None else self.previous_steer
        steer=limit_steer_rate(prev,float(np.clip(steer,-limit,limit)),math.radians(self.cfg.max_steer_rate_deg),dt)
        if abs(actual_steer)>math.radians(3):
            self.corner_active=True;self.corner_release=0.
        elif self.corner_active and abs(actual_steer)<=math.radians(2):
            self.corner_release+=dt
            if self.corner_release>=.2:self.corner_active=False
        else:self.corner_release=0.
        cap=min(s.autonomy_speed_cap,s.corner_speed_cap if self.corner_active else s.autonomy_speed_cap)
        wanted=max(0.,min(wanted,cap))
        # Ramp increases only. Stop and reduced speed requests are immediate commands;
        # actual braking remains a property of the external VESC/vehicle chain.
        command_speed=min(wanted,self.previous_speed+s.acceleration*dt)
        if wanted==0:command_speed=0.
        self.previous_speed=command_speed;self.previous_steer=steer
        result=dict(status=dbg.get('guard','ok'),speed_estimate=speed,steering_estimate=actual_steer,
            corner_active=self.corner_active,speed_cap=cap,planner_speed=wanted)
        for key in ('guard_free','guard_clear','guard_candidates'):
            if key in dbg:result[key]=dbg[key]
        return steer,command_speed,result
