import subprocess,socket,time,struct,json,hashlib,csv
from pathlib import Path
out=Path('build/board_static_5min_20261030'); out.mkdir(exist_ok=True)
log=(out/'openocd.log').open('w')
p=subprocess.Popen(['openocd','-f','tools/dap_openocd.cfg','-c','gdb port disabled','-c','telnet port disabled','-c','tcl port 16667'],stdout=log,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
s=None
try:
 for i in range(30):
  try:s=socket.create_connection(('127.0.0.1',16667),timeout=2);break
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
 import math,statistics,datetime
 rows=[];start=time.monotonic();started=datetime.datetime.now().astimezone().isoformat()
 print('STATIC_CAPTURE_STARTED: keep board and cables untouched for 300 seconds',flush=True)
 with (out/'live.csv').open('w',newline='',encoding='utf-8') as f:
  writer=None
  for i in range(1501):
   ins=read(0x200031fc,20);bmi=read(0x20001868,80)
   cal=read(0x200031dc,32);v=read(0x2000c2f8+704,24)
   bias=read(0x2000c2f8+300,12);rest=read(0x2000c2f8+232,1)
   real=lambda b,o:struct.unpack_from('<f',b,o)[0]
   row={'elapsed_s':time.monotonic()-start,'valid':bool(ins[0]),'pitch_deg':real(ins,4),'yaw_deg':real(ins,8),'yaw_total_deg':real(ins,12),'roll_deg':real(ins,16),'data_valid':bool(bmi[0]),'offsets_init':bool(bmi[1]),'temperature_c':real(bmi,28),'offset_x':real(bmi,48),'offset_y':real(bmi,52),'offset_z':real(bmi,56),'sensor_status':bmi[76],'calibration_state':cal[0],'saved':bool(cal[29]),'vqf_ready':bool(v[17]),'vqf_fault':bool(v[18]),'rest_detected':bool(rest[0])}
   for axis,name in enumerate(('x','y','z')):
    row['gyro_'+name+'_rad_s']=real(bmi,16+4*axis)
    row['accel_'+name+'_m_s2']=real(bmi,4+4*axis)
    row['vqf_bias_'+name+'_rad_s']=real(bias,4*axis)
   assert all(math.isfinite(value) for value in row.values() if isinstance(value,float)), 'Nonfinite telemetry'
   if writer is None:writer=csv.DictWriter(f,fieldnames=row);writer.writeheader()
   writer.writerow(row);f.flush();rows.append(row)
   if i%150==0:print(json.dumps({k:row[k] for k in ('elapsed_s','valid','temperature_c','yaw_deg','pitch_deg','roll_deg','vqf_fault','rest_detected')}),flush=True)
   if i<1500:time.sleep(max(0,start+(i+1)*.2-time.monotonic()))
 def stats(key,subset):
  xs=[r['elapsed_s'] for r in subset];ys=[r[key] for r in subset]
  xm=statistics.mean(xs);ym=statistics.mean(ys)
  slope=sum((x-xm)*(y-ym) for x,y in zip(xs,ys))/sum((x-xm)**2 for x in xs)
  first=[r[key] for r in subset if r['elapsed_s']<=xs[0]+30]
  last=[r[key] for r in subset if r['elapsed_s']>=xs[-1]-30]
  return {'start':ys[0],'end':ys[-1],'change':ys[-1]-ys[0],'min':min(ys),'max':max(ys),'peak_to_peak':max(ys)-min(ys),'std':statistics.pstdev(ys),'linear_slope_per_min':slope*60,'first_30s_mean':statistics.mean(first),'last_30s_mean':statistics.mean(last),'mean_window_change':statistics.mean(last)-statistics.mean(first),'max_adjacent_step':max(abs(b-a) for a,b in zip(ys,ys[1:]))}
 summary={'capture_started_local':started,'elf_sha256':hashlib.sha256(elf).hexdigest(),'verified_flash_bytes':checked,'samples':len(rows),'duration_s':rows[-1]['elapsed_s'],'sample_interval_s':.2,'target_state':cmd('stm32h7x.cpu0 curstate'),'all_pose_valid':all(r['valid'] and r['vqf_ready'] for r in rows),'all_calibration_loaded':all(r['saved'] and r['offsets_init'] for r in rows),'any_fault':any(r['vqf_fault'] or r['sensor_status']!=0 for r in rows),'data_valid_false_samples':sum(not r['data_valid'] for r in rows),'calibration_states':sorted(set(r['calibration_state'] for r in rows)),'rest_detected_fraction':sum(r['rest_detected'] for r in rows)/len(rows),'all_offsets_unchanged':all(r[k]==rows[0][k] for r in rows for k in ('offset_x','offset_y','offset_z'))}
 for key in ('yaw_deg','yaw_total_deg','pitch_deg','roll_deg','temperature_c'):
  summary[key]=stats(key,rows)
 summary['after_first_60s']={key:stats(key,[r for r in rows if r['elapsed_s']>=60]) for key in ('yaw_deg','yaw_total_deg','pitch_deg','roll_deg')}
 (out/'summary.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
 print('STATIC_CAPTURE_FINISHED',flush=True);print(json.dumps(summary,indent=2),flush=True)
finally:
 if s:
  try:cmd('shutdown')
  except Exception:pass
  s.close()
 try:p.wait(timeout=5)
 except subprocess.TimeoutExpired:p.terminate();p.wait(timeout=5)
 log.close()