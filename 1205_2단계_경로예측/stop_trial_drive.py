#!/usr/bin/env python3
"""Zero the owned trial's command chain before its launch is terminated."""
import os,signal,time
from pathlib import Path
import rclpy
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParametersAtomically
from std_msgs.msg import Float64
from ackermann_msgs.msg import AckermannDriveStamped
root=Path(__file__).resolve().parent
# Stop only this workspace's manual guard so it cannot race the stop command.
expected=['/usr/bin/python3',str(root/'manual_drive_guard.py'),'--allow-autonomy']
owned=False
for proc in Path('/proc').glob('[0-9]*'):
 try:
  args=(proc/'cmdline').read_bytes().split(b'\0')
  args=[a.decode() for a in args if a]
  if len(args)==3 and args[1:]==expected[1:]:
   owned=True
   os.kill(int(proc.name),signal.SIGINT)
 except (OSError,UnicodeError):pass
if not owned:raise SystemExit('This workspace is not running; no stop commands were sent')
rclpy.init();node=rclpy.create_node('website_trial_stop');seen=[]
pub=node.create_publisher(AckermannDriveStamped,'/teleop',10)
node.create_subscription(Float64,'/commands/motor/speed',lambda m:seen.append(m.data),10)
client=node.create_client(SetParametersAtomically,'/deadman_gate/set_parameters_atomically')
future=None
if client.wait_for_service(timeout_sec=.5):
 future=client.call_async(SetParametersAtomically.Request(parameters=[Parameter('max_speed',value=0.).to_parameter_msg()]))
start=time.monotonic()
while time.monotonic()-start<3:
 m=AckermannDriveStamped();m.header.stamp=node.get_clock().now().to_msg();pub.publish(m)
 rclpy.spin_once(node,timeout_sec=.02)
 if time.monotonic()-start>.8 and len(seen)>=10 and all(v==0. for v in seen[-10:]):break
ok=len(seen)>=10 and all(v==0. for v in seen[-10:])
node.destroy_node();rclpy.try_shutdown()
if not ok:raise SystemExit('Motor zero command could not be confirmed')
print('Motor zero command confirmed')
