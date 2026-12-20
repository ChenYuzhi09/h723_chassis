import subprocess,socket,time,struct,json,hashlib,csv
from pathlib import Path
out=Path('build/board_dynamic_20261031/yaw_02'); out.mkdir(exist_ok=True)
log=(out/'openocd.log').open('w')
p=subprocess.Popen(['openocd','-f','tools/dap_openocd.cfg','-c','gdb port disabled','-c','telnet port disabled','-c','tcl port 16669'],stdout=log,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
s=None
try:
 for i in range(30):
  try:s=socket.create_connection(('127.0.0.1',16669),timeout=2);break
  except OSError:time.sleep(.2)
 if s is None:raise RuntimeError('OpenOCD connection failed')
 s.settimeout(10)
 def cmd(c):
  s.sendall(c.encode()+b'\x1a'); data=b''
  while b'\x1a' not in data:
   part=s.recv(65536)
   if not part:raise RuntimeError('OpenOCD disconnected')
   data+=part
  return data.split(b'\x1a')[0].decode().strip()
 cmd('cmsis-dap quirk enable');cmd('poll')
 assert cmd('stm32h7x.cpu0 curstate')=='running'
 def read(address,n):
  data=bytearray()
  for offset in range(0,n,44):
   length=min(44,n-offset)
   for retry in range(3):
    result=cmd(f'read_memory {address+offset:#x} 8 {length}')
    try:
     values=[int(x,0) for x in result.split()]
     assert len(values)==length and all(0<=x<=255 for x in values)
     data.extend(values);break
    except (ValueError,AssertionError):
     if retry==2:raise RuntimeError(f'Read failed at {address+offset:#x}: {result}')
     time.sleep(.05)
  return bytes(data)
 elf=Path('build/keil/mc02_h723_framework.axf').read_bytes()
 phoff=struct.unpack_from('<I',elf,28)[0]; phsize,phnum=struct.unpack_from('<HH',elf,42)
 checked=0
 for i in range(phnum):
  typ,off,va,pa,fs,ms,flags,align=struct.unpack_from('<8I',elf,phoff+i*phsize)
  if typ!=1 or not 0x08000000<=pa<0x080c0000:continue
  actual=bytearray()
  for block in range(0,fs,4096):
   actual.extend(read(pa+block,min(4096,fs-block)))
   if block%32768==0:print(f'Flash compared {block}/{fs} bytes',flush=True)
  (out/f'flash_{pa:08x}.bin').write_bytes(actual)
  assert actual==elf[off:off+fs],f'Firmware mismatch at segment {pa:#x}'
  checked+=fs
 assert checked>0
 print(f'Firmware verified: {checked} bytes match ELF',flush=True)
 import math,datetime
 (out/'ready.flag').write_text('Image verified; waiting for host start marker')
 print('READY_FOR_HAND_ROTATION: waiting for start.flag',flush=True)
 deadline=time.monotonic()+300
 while not (out/'start.flag').exists():
  if time.monotonic()>deadline:raise TimeoutError('No start marker')
  time.sleep(.1)
 start=time.monotonic();rows=[];stop_at=None
 print('DYNAMIC_CAPTURE_STARTED',flush=True)
 with (out/'live.csv').open('w',newline='',encoding='utf-8') as f:
  writer=None;i=0
  while True:
   ins=read(0x200031fc,32);bmi=read(0x20001868,80)
   cal=read(0x200031dc,32);v=read(0x2000c2f8+704,24)
   rest=read(0x2000c2f8+232,1)
   real=lambda b,o:struct.unpack_from('<f',b,o)[0]
   row={'elapsed_s':time.monotonic()-start,'valid':bool(ins[0]),'pitch_deg':real(ins,4),'yaw_deg':real(ins,8),'yaw_total_deg':real(ins,12),'roll_deg':real(ins,16),'pitch_gyro_deg_s':real(ins,20),'yaw_gyro_deg_s':real(ins,24),'roll_gyro_deg_s':real(ins,28),'data_valid':bool(bmi[0]),'temperature_c':real(bmi,28),'offsets_init':bool(bmi[1]),'offset_x':real(bmi,48),'offset_y':real(bmi,52),'offset_z':real(bmi,56),'sensor_status':bmi[76],'calibration_state':cal[0],'saved':bool(cal[29]),'vqf_ready':bool(v[17]),'vqf_fault':bool(v[18]),'rest_detected':bool(rest[0])}
   for axis,name in enumerate(('x','y','z')):
    row['gyro_'+name+'_rad_s']=real(bmi,16+4*axis)
    row['accel_'+name+'_m_s2']=real(bmi,4+4*axis)
   assert all(math.isfinite(value) for value in row.values() if isinstance(value,float))
   if writer is None:writer=csv.DictWriter(f,fieldnames=row);writer.writeheader()
   writer.writerow(row);f.flush();rows.append(row)
   if i%100==0:print(json.dumps({k:row[k] for k in ('elapsed_s','valid','yaw_total_deg','pitch_deg','roll_deg','yaw_gyro_deg_s','vqf_fault')}),flush=True)
   if (out/'stop.flag').exists() and stop_at is None:stop_at=time.monotonic()+5
   if time.monotonic()-start>=180 or (stop_at is not None and time.monotonic()>=stop_at):break
   i+=1;time.sleep(max(0,start+i*.1-time.monotonic()))
 summary={'segment':'flat_board_horizontal_rotation_02','elf_sha256':hashlib.sha256(elf).hexdigest(),'verified_flash_bytes':checked,'samples':len(rows),'duration_s':rows[-1]['elapsed_s'],'target_state':cmd('stm32h7x.cpu0 curstate'),'stop_requested':stop_at is not None,'all_pose_valid':all(r['valid'] and r['vqf_ready'] for r in rows),'any_fault':any(r['vqf_fault'] or r['sensor_status']!=0 for r in rows),'calibration_states':sorted(set(r['calibration_state'] for r in rows))}
 for key in ('yaw_total_deg','pitch_deg','roll_deg','gyro_x_rad_s','gyro_y_rad_s','gyro_z_rad_s'):
  vals=[r[key] for r in rows];summary[key]={'start':vals[0],'end':vals[-1],'min':min(vals),'max':max(vals),'range':max(vals)-min(vals)}
 (out/'summary.json').write_text(json.dumps(summary,indent=2),encoding='utf-8');print(json.dumps(summary,indent=2),flush=True)
finally:
 if s:
  try:cmd('shutdown')
  except Exception:pass
  s.close()
 try:p.wait(timeout=5)
 except subprocess.TimeoutExpired:p.terminate();p.wait(timeout=5)
 log.close()