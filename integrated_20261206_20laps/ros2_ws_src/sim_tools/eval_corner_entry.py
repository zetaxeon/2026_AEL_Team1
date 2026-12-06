#!/usr/bin/env python3
"""Independent 90-degree corridor simulation; controller receives LaserScan only.

Kinematic bicycle, 18-degree physical stop, actuator lag/rate, 200-Hz physics,
20-Hz sensing. Exact rectangle/line-segment SAT checks every physics step.
This is a geometry/actuator test, not a tyre-slip or hardware validation.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import sys
import time
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'gap_follow'))
from gap_follow.core import GapFollowConfig
from gap_follow.corner_entry import DriveController


def corridor(width, exit_width, direction, wall_x=4.5):
    h = width/2
    s = np.array([[-4, -h, wall_x, -h], [-4, h, wall_x-exit_width, h],
                  [wall_x, -h, wall_x, 5], [wall_x-exit_width, h, wall_x-exit_width, 5]], float)
    s[:, [1, 3]] *= direction
    return s


def raycast(segments, pose, angles, offset, far=5):
    x, y, yaw = pose
    origin = np.array([x+offset*np.cos(yaw), y+offset*np.sin(yaw)])
    p = segments[:, :2] - origin
    edge = segments[:, 2:] - segments[:, :2]
    d = np.column_stack((np.cos(angles+yaw), np.sin(angles+yaw)))
    den = d[:, None, 0]*edge[None, :, 1]-d[:, None, 1]*edge[None, :, 0]
    with np.errstate(divide='ignore', invalid='ignore'):
        t=(p[None,:,0]*edge[None,:,1]-p[None,:,1]*edge[None,:,0])/den
        u=(p[None,:,0]*d[:,None,1]-p[None,:,1]*d[:,None,0])/den
    hit=(np.abs(den)>1e-10)&(t>0)&(u>=0)&(u<=1)
    return np.minimum(np.where(hit,t,np.inf).min(axis=1),far)


def rectangle(pose, cfg):
    x,y,a=pose
    local=np.array([[cfg.car_front,cfg.car_width/2],[-cfg.car_rear,cfg.car_width/2],
                    [-cfg.car_rear,-cfg.car_width/2],[cfg.car_front,-cfg.car_width/2]])
    c,s=np.cos(a),np.sin(a)
    return local@np.array([[c,s],[-s,c]])+np.array([x,y])


def body_clearance(poly, walls):
    # SAT uses vehicle axes and each wall's normal: exact segment/rectangle intersection.
    pa,pb=walls[:,:2],walls[:,2:]
    edge=pb-pa
    axes=np.vstack((poly[1]-poly[0],poly[2]-poly[1],np.column_stack((-edge[:,1],edge[:,0]))))
    axes/=np.linalg.norm(axes,axis=1)[:,None]
    pr=poly@axes.T
    wa,wb=pa@axes.T,pb@axes.T
    overlap=(np.minimum(wa,wb)<=pr.max(axis=0)+1e-10)&(np.maximum(wa,wb)>=pr.min(axis=0)-1e-10)
    if np.any(overlap.all(axis=1)):
        return 0.0
    def distance(points,a,b):
        e=b-a
        v=points[:,None,:]-a[None,:,:]
        t=np.clip(np.sum(v*e[None,:,:],axis=2)/np.sum(e*e,axis=1),0,1)
        return np.linalg.norm(v-t[:,:,None]*e[None,:,:],axis=2).min()
    return float(min(distance(poly,pa,pb),distance(np.vstack((pa,pb)),poly,np.roll(poly,-1,axis=0))))


def run(cfg,width=1.0,exit_width=1.0,direction=1,seed=0,noise=0.0,dropout=0.0,
        speed_gain=1.0,delay=0.10,steer_gain=1.0,steer_bias=0.0,trace_path=None):
    rng=np.random.default_rng(seed)
    walls=corridor(width,exit_width,direction)
    pose=np.array([0.0,rng.uniform(-.08,.08),rng.uniform(-.035,.035)])
    dt=.005
    angles=np.linspace(-2.35,2.35,1080)
    cfg.validate()
    ctl=DriveController()
    v=delta=0.0
    target_s=target_v=0.0
    commands=[]
    rows=[]
    clearance=np.inf
    phase_time={}
    cb=[]
    result='timeout'
    no_motion=0.0
    max_wheel=0.0
    prepare_y=None
    turn_y=None
    turn_x=None
    prevphase='FOLLOW'
    for k in range(int(35/dt)):
        t=k*dt
        if k%10==0:
            scan=raycast(walls,pose,angles,cfg.lidar_offset_x)
            if noise: scan+=rng.normal(0,noise,len(scan))
            if dropout: scan[rng.random(len(scan))<dropout]=0
            start=time.perf_counter()
            st,sp,dbg=ctl.compute(scan,angles[0],angles[1]-angles[0],cfg,dt=.05,range_max=30)
            cb.append((time.perf_counter()-start)*1000)
            commands.append((t+delay,st,sp))
            if ctl.phase != prevphase:
                phase_time.setdefault(ctl.phase,round(t,3))
                if ctl.phase=='PREPARE' and prepare_y is None: prepare_y=pose[1]*direction
                if ctl.phase=='TURN' and turn_y is None: turn_y=pose[1]*direction;turn_x=pose[0]
                prevphase=ctl.phase
            rows.append((t,*pose,v,delta,st,sp,ctl.phase,ctl.direction,dbg.get('front',0),
                         dbg.get('alpha',0),dbg.get('corner_arc_clearance',-1),dbg.get('corner_path_clearance',-1)))
        while commands and commands[0][0]<=t:
            _,target_s,target_v=commands.pop(0)
        desired=np.clip(target_s*steer_gain+math.radians(steer_bias),-math.radians(18),math.radians(18))
        delta+=float(np.clip((desired-delta)*dt/.08,-math.radians(180)*dt,math.radians(180)*dt))
        v+=(target_v*speed_gain-v)*dt/.18
        max_wheel=max(max_wheel,abs(delta))
        yawrate=v*np.tan(delta)/cfg.wheelbase
        pose[0]+=v*np.cos(pose[2]+yawrate*dt/2)*dt
        pose[1]+=v*np.sin(pose[2]+yawrate*dt/2)*dt
        pose[2]+=yawrate*dt
        d=body_clearance(rectangle(pose,cfg),walls)
        clearance=min(clearance,d)
        if d<=0:
            result='collision';break
        if direction*pose[1]>2.5 and abs(np.angle(np.exp(1j*(pose[2]-direction*np.pi/2))))<.4:
            result='finish';break
        no_motion=no_motion+dt if v<.02 and t>2 else 0
        if no_motion>3:
            result='stall';break
    if trace_path:
        with open(trace_path,'w',newline='') as f:
            w=csv.writer(f);w.writerow(('t','x','y','yaw','v','wheel','steer_cmd','speed_cmd','phase','direction','front','alpha','arc_clear','path_clear'));w.writerows(rows)
    return dict(result=result,time=round(t,3),clearance=round(clearance,4),width=width,exit_width=exit_width,
                direction=direction,seed=seed,noise=noise,dropout=dropout,speed_gain=speed_gain,delay=delay,
                steer_gain=steer_gain,steer_bias=steer_bias,max_wheel_deg=round(math.degrees(max_wheel),4),
                prepare_y=prepare_y,turn_y=turn_y,turn_x=turn_x,phases=phase_time,
                cb_ms_p95=round(float(np.percentile(cb,95)),3))


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--out',default='validation/corners')
    ap.add_argument('--runs',type=int,default=3)
    ap.add_argument('--widths',type=float,nargs='+',default=[.9,1.0,1.2])
    ap.add_argument('--noise',type=float,default=0)
    ap.add_argument('--dropout',type=float,default=0)
    ap.add_argument('--speed-gain',type=float,default=1)
    ap.add_argument('--delay',type=float,default=.1)
    ap.add_argument('--max-speed',type=float,default=.6,help='LiDAR command speed cap (downstream gate equivalent)')
    ap.add_argument('--controllers',nargs='+',choices=['ftg','entry'],default=['ftg','entry'])
    ap.add_argument('--seeds',type=int,nargs='+',default=None)
    ap.add_argument('--set',nargs='*',default=[],metavar='KEY=VAL')
    a=ap.parse_args();out=ROOT/a.out;out.mkdir(parents=True,exist_ok=True)
    import yaml
    cfgdict=yaml.safe_load((ROOT/'team1_bringup/config/params.yaml').read_text())['gap_follow']['ros__parameters']
    for assignment in a.set:
        key,value=assignment.split('=',1)
        if key not in GapFollowConfig.__dataclass_fields__:
            raise SystemExit(f'Unknown configuration field: {key}')
        cfgdict[key]=yaml.safe_load(value)
    rows=[]
    for controller in a.controllers:
        enabled=controller=='entry'
        cfg=GapFollowConfig.from_dict(dict(cfgdict,use_corner_entry=enabled,max_speed=a.max_speed))
        for width in a.widths:
            for direction in (1,-1):
                for seed in (a.seeds if a.seeds is not None else range(a.runs)):
                    tag=f'{"entry" if enabled else "ftg"}_w{width:g}_{direction}_{seed}'
                    row=run(cfg,width,width,direction,seed,a.noise,a.dropout,a.speed_gain,a.delay,
                            trace_path=out/f'{tag}.csv')
                    row['controller']='entry' if enabled else 'ftg'
                    row['set']=' '.join(a.set)
                    rows.append(row)
                    print(tag,row,flush=True)
                    (out/'summary.json').write_text(json.dumps(rows,indent=2))
    print('SUMMARY', {c:{r:sum(x['controller']==c and x['result']==r for x in rows)
                            for r in ('finish','collision','stall','timeout')} for c in ('ftg','entry')})


if __name__=='__main__':main()
