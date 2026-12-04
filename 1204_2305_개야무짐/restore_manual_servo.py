# Restore servo PWM using transient SET_APPCONF_NO_STORE only; no motor commands.
import os,termios,tty,select,time,binascii,json,pathlib,struct,fcntl,hashlib
p=pathlib.Path('/home/hyu/codex_corner_ws_20261204/validation');fd=os.open('/dev/ttyACM0',os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
saved=termios.tcgetattr(fd);buf=bytearray();sent=[]
def request(cid, body=b''):
 assert cid in (0,17,149)
 payload=bytes([cid])+body;header=bytes([2,len(payload)]) if len(payload)<256 else bytes([3])+len(payload).to_bytes(2,'big');packet=header+payload+binascii.crc_hqx(payload,0).to_bytes(2,'big')+bytes([3])
 assert os.write(fd,packet)==len(packet);sent.append(cid);deadline=time.monotonic()+3
 while time.monotonic()<deadline:
  ready,_,_=select.select([fd],[],[],.1)
  if ready:buf.extend(os.read(fd,8192))
  while len(buf)>=2:
   if buf[0] not in (2,3,4):del buf[0];continue
   h=buf[0]
   if len(buf)<h:break
   length=int.from_bytes(buf[1:h],'big')
   if not 0<length<65000:del buf[0];continue
   total=h+length+3
   if len(buf)<total:break
   data=bytes(buf[h:h+length]);crc=int.from_bytes(buf[h+length:h+length+2],'big')
   if buf[total-1]!=3 or binascii.crc_hqx(data,0)!=crc:del buf[0];continue
   del buf[:total]
   if data[0]==cid:return data
 raise RuntimeError('No CRC-valid response for GET request '+str(cid))
try:
 fcntl.ioctl(fd,termios.TIOCEXCL);tty.setraw(fd,termios.TCSANOW)
 before=request(17)
 assert len(before)==494 and int.from_bytes(before[1:5],'big')==0x1d003a2c
 assert before[32] in (0,1)
 (p/'manual_servo_before.hex').write_text(before.hex()+'\n')
 target=bytearray(before);target[32]=1
 if before[32] == 0:
  ack=request(149,bytes(target[1:]));assert ack==bytes([149])
 after=request(17);assert after==bytes(target)
 result={'servo_out_enable_before':before[32],'servo_out_enable_after':after[32],'changed_payload_offsets':[i for i,(a,b) in enumerate(zip(before,after)) if a!=b],'sent_command_ids':sent,'persistent_storage_written':False,'mode':'temporary servo PWM restored for user-authorized manual driving; no EEPROM write'}
 (p/'manual_servo_restore.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True)
finally:
 termios.tcsetattr(fd,termios.TCSANOW,saved);os.close(fd)
