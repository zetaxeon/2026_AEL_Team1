"""Offline A/B/Unified replay; closed bags, no ROS node / command publication."""
import sys,json,sqlite3,numpy as np,yaml,bisect,argparse
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--variant',choices=['B','U'],required=True);a=p.parse_args()
root=Path('/tmp/lidar_1204_unified_20261204');data=Path('/tmp/1204_drive_comparison')
package=root/'src/gap_follow' if a.variant=='U' else root/'sources/ssh_v2/gap_follow'
sys.path.insert(0,str(package))
from gap_follow.core import GapFollowConfig,compute_drive,limit_steer_rate
from gap_follow.gap_stability import GapTracker
if a.variant=='U':from gap_follow.unified_controller import UnifiedController
cfg=GapFollowConfig.from_dict(yaml.safe_load(open(root/'config/corner_drive.yaml'))['/corner_trial/gap_follow']['ros__parameters']).validate()
cases=[q for q in json.load(open(data/'comparison_replays.json')) if q['session']=='improved_2320'];series=json.load(open(data/'improved_2320_series.json'));ad=np.array(series['/drive_auto']);at=ad[:,0];bag=Path('/home/hyu/codex_1204_candidate_ws_20261204/bags/drive_20261204_232041_539360')
results=[]
for case in cases:
 start,end=case['start'],case['end'];scans=[]
 for db in sorted(bag.glob('*.db3')):
  c=sqlite3.connect(str(db));tid=c.execute("select id from topics where name='/scan'").fetchone()[0]
  from sensor_msgs.msg import LaserScan
  from rclpy.serialization import deserialize_message
  for t,blob in c.execute('select timestamp,data from messages where topic_id=? and timestamp between ? and ? order by timestamp',(tid,int((start-2)*1e9),int((end+.1)*1e9))):scans.append((t/1e9,deserialize_message(blob,LaserScan)))
  c.close()
 tracker=GapTracker();ctl=UnifiedController() if a.variant=='U' else None;last=None;prev=ad[max(0,bisect.bisect_left(at,scans[0][0])-1),2];rows=[]
 for t,m in scans:
  stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9;dt=.05 if last is None else float(np.clip(stamp-last,0,.2));last=stamp
  if ctl:steer,speed,d=ctl.compute(m.ranges,m.angle_min,m.angle_increment,cfg,range_min=m.range_min,range_max=m.range_max,dt=dt)
  else:steer,speed,d=compute_drive(m.ranges,m.angle_min,m.angle_increment,cfg,range_min=m.range_min,range_max=m.range_max,tracker=tracker,dt=dt)
  prev=limit_steer_rate(prev,steer,np.deg2rad(cfg.max_steer_rate_deg),dt)
  if start<=t<=end:rows.append(dict(t=t,steer=float(np.rad2deg(prev)),alpha=float(np.rad2deg(d['alpha'])),speed=speed,ok=d['ok'],narrow=d.get('fallback_candidate') is not None,held=d.get('held_direction',False)))
 def transitions(key,threshold):
  seq=[]
  for q in rows:
   if abs(q[key])>=threshold:
    sign=int(np.sign(q[key]))
    if not seq or seq[-1][1]!=sign:seq.append((q['t'],sign))
  return seq
 st=transitions('steer',3);ta=transitions('alpha',5)
 item=dict(run=case['number'],variant=a.variant,layout=case['layout'],duration=end-start,direction=case['direction'],target_reversals=len(ta)-1,steer_reversals=len(st)-1,rapid_returns=sum(t1-t0<=.6 for (t0,_),(t1,_) in zip(st,st[1:])),variation=float(np.abs(np.diff([q['steer'] for q in rows])).sum()),held_frames=sum(q['held'] for q in rows),narrow_frames=sum(q['narrow'] for q in rows),rows=rows)
 results.append(item);print(json.dumps({k:v for k,v in item.items() if k!='rows'}),flush=True)
(root/('replay_'+a.variant+'.json')).write_text(json.dumps(results,indent=2))
