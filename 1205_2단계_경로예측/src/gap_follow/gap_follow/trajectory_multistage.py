"""Experimental two-stage LiDAR rollout candidate. Offline only, no ROS integration."""
from dataclasses import dataclass
import math
import numpy as np
from .unified_controller import UnifiedController

@dataclass
class MultiStageOptions:
    margin: float = .035
    horizon: float = 3.0
    spatial_step: float = .06
    steering_step_deg: float = 2.
    front: float = .40
    rear: float = .135
    clearance_weight: float = .8
    free_weight: float = 1.8
    target_weight: float = .45
    continuity_weight: float = .35
    max_speed: float = 4.
    braking_deceleration: float = .8
    reaction_s: float = .15
    min_required: float = .65
    clearance_horizon: float = 1.2
    prefer_safe_base: bool = False
    base_commit_distance: float = 1.6
    preserve_safe_base_speed: bool = False
    switch_distance: float = 1.2

    def __post_init__(self):
        values=vars(self)
        if any(isinstance(v,(int,float)) and not isinstance(v,bool) and not np.isfinite(v) for v in values.values()):
            raise ValueError('Guard options must be finite')
        if not (0. <= self.margin <= .2 and .02 <= self.spatial_step <= .10 and 1. <= self.horizon <= 5.):
            raise ValueError('Invalid geometric guard limits')
        if not (self.braking_deceleration > 0 and self.front > 0 and self.rear >= 0 and self.switch_distance > 0 and self.steering_step_deg > 0):
            raise ValueError('Invalid motion guard limits')

class MultiStageController:
    def __init__(self, options=None):
        self.options = options or MultiStageOptions()
        self.base = UnifiedController()
        self.previous = 0.
        self.last_speed = 0.
        self.steer_state = 0.

    def reset(self):
        self.base.reset(); self.previous=0.; self.last_speed=0.; self.steer_state=0.

    def compute(self, ranges, angle_min, angle_increment, cfg, dt=.05,
                range_min=.15, range_max=8., current_speed=None, current_steer=None):
        if any(value is not None and not np.isfinite(value) for value in (current_speed,current_steer,dt)):
            self.reset();return 0.,0.,dict(ok=False,guard='invalid_motion_state')
        base_steer, base_speed, dbg = self.base.compute(ranges, angle_min, angle_increment, cfg,
                dt=dt, range_min=range_min, range_max=range_max)
        pre=np.asarray(dbg.get('pre',[]),float)
        if len(pre)<3 or dbg.get('valid_ratio',0)<.15:
            self.reset(); return 0.,0.,dict(dbg,guard='insufficient_scan')
        start=dbg['roi'][0];angles=angle_min+(start+np.arange(len(pre)))*angle_increment
        good=np.isfinite(pre)&(pre>=range_min)&(pre<min(range_max,cfg.max_range)-.01)
        pts=np.c_[pre[good]*np.cos(angles[good])+cfg.lidar_offset_x,pre[good]*np.sin(angles[good])]
        if not len(pts):
            self.reset();return 0.,0.,dict(dbg,guard='no_surface_evidence')
        rate=math.radians(cfg.max_steer_rate_deg)
        if current_steer is None:
            self.steer_state+=float(np.clip(self.previous-self.steer_state,-rate*max(0.,dt),rate*max(0.,dt)))
        else:
            self.steer_state=float(current_steer)
        opt=self.options;limit=min(20.,cfg.max_steering_angle_deg)*math.pi/180
        candidate=np.unique(np.r_[np.linspace(-limit,limit,int(math.ceil(2*math.degrees(limit)/opt.steering_step_deg))+1),np.clip(base_steer,-limit,limit),np.clip(self.previous,-limit,limit)])
        pairs=np.unique(np.round(np.array([(a,b) for a in candidate for b in (a,0.,-a,base_steer)]),10),axis=0)
        candidate=pairs[:,0];continuation=pairs[:,1]
        n=len(candidate);x=np.zeros(n);y=np.zeros(n);yaw=np.zeros(n);delta=np.full(n,self.steer_state)
        free=np.full(n,opt.horizon);min_clear=np.full(n,.6);live=np.ones(n,bool)
        measured=max(0.,float(self.last_speed if current_speed is None else current_speed))
        probe_speed=max(.75,measured)
        distances=np.arange(0,opt.horizon+1e-6,opt.spatial_step)
        rate=math.radians(cfg.max_steer_rate_deg)
        # Endpoint returns are surfaces, not certified empty space. We check each
        # candidate body against those surfaces without using the map/goal path.
        for distance in distances:
            c=np.cos(yaw);s=np.sin(yaw)
            px=pts[None,:,0]-x[:,None];py=pts[None,:,1]-y[:,None]
            bx=px*c[:,None]+py*s[:,None];by=-px*s[:,None]+py*c[:,None]
            dx=np.maximum(np.maximum(-opt.rear-bx,bx-opt.front),0.)
            dy=np.maximum(abs(by)-cfg.car_width/2,0.)
            clearance=np.sqrt(dx*dx+dy*dy).min(axis=1)
            hit=live&(clearance<opt.margin)
            free[hit]=max(0.,distance-opt.spatial_step);live[hit]=False
            if .18 <= distance <= opt.clearance_horizon:
                min_clear[live]=np.minimum(min_clear[live],clearance[live])
            if not live.any():break
            phase_target=np.where(distance>=opt.switch_distance,continuation,candidate)
            delta+=np.clip(phase_target-delta,-rate*opt.spatial_step/probe_speed,rate*opt.spatial_step/probe_speed)
            dyaw=np.tan(delta)/cfg.wheelbase*opt.spatial_step
            x+=np.cos(yaw+dyaw/2)*opt.spatial_step;y+=np.sin(yaw+dyaw/2)*opt.spatial_step;yaw+=dyaw
        required=max(opt.min_required,min(1.45,.55+measured*.4))
        feasible=free>=required
        if not feasible.any():
            # No unconditional remembered direction is permitted past this gate.
            # Keep a bounded command while requesting a stop; plant braking is
            # evaluated independently in the benchmark, not assumed immediate.
            self.last_speed=0.
            return self.previous,0.,dict(dbg,guard='no_feasible_arc',guard_free=float(free.max()))
        scale=max(limit,1e-6)
        score=opt.free_weight*np.minimum(free,opt.horizon)+opt.clearance_weight*np.minimum(min_clear,.4)
        score-=opt.target_weight*abs(candidate-base_steer)/scale
        score-=opt.continuity_weight*abs(candidate-self.previous)/scale
        score-=.10*abs(candidate)/scale
        score-=.05*abs(continuation-candidate)/scale
        score[~feasible]=-np.inf;j=int(np.argmax(score))
        base_index=int(np.argmin(abs(candidate-base_steer)+abs(continuation-base_steer)))
        pass_through=opt.prefer_safe_base and feasible[base_index] and free[base_index]>=max(required,opt.base_commit_distance)
        if pass_through:
            j=base_index
        chosen=float(np.clip(candidate[j],-limit,limit))
        # Clearance-distance speed bound. This is a configurable assumed braking
        # model and does not imply the real vehicle achieves this deceleration.
        available=max(0.,free[j]-.30)
        a=opt.braking_deceleration;rt=opt.reaction_s
        bound=max(0.,-a*rt+math.sqrt((a*rt)**2+2*a*available))
        steer_fraction=abs(chosen)/max(limit,1e-6)
        desired=min(cfg.max_speed,opt.max_speed,bound)
        # Retain a gradual turning penalty; replace narrow forward-sector
        # slowdown by observed swept-arc clearance instead.
        desired*=1.-.20*steer_fraction
        if pass_through and opt.preserve_safe_base_speed:
            desired=min(cfg.max_speed,opt.max_speed,base_speed)
        if free[j]<.45:desired=0.
        self.previous=chosen;self.last_speed=desired
        dbg.update(guard='pass_through' if pass_through else 'ok',guard_free=float(free[j]),guard_candidates=int(feasible.sum()),guard_clear=float(min_clear[j]),base_steer=float(base_steer),base_speed=float(base_speed))
        return chosen,float(desired),dbg
