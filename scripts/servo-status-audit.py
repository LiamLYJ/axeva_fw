"""Bounded torque-off protocol audit. Only READ opcode 0x02 is implemented."""
from pathlib import Path
import argparse,array,datetime,fcntl,hashlib,importlib.util,json,os,select,termios,time
ROOT=next(p for p in Path(__file__).resolve().parents if (p/'scripts/init_stand_switch.py').is_file())
spec=importlib.util.spec_from_file_location('init_stand_switch',ROOT/'scripts/init_stand_switch.py');s=importlib.util.module_from_spec(spec);spec.loader.exec_module(s)

def request(sid,address,count):
 assert sid in s.IDS and (address,count) in ((40,31),(65,1),(56,2),(40,1))
 body=bytes([sid,4,2,address,count]);return b'\xff\xff'+body+bytes([(~sum(body))&255])

def decode(raw,sid,count,sent):
 size=count+6
 for i in range(max(0,len(raw)-size+1)):
  f=bytes(raw[i:i+size])
  if f[:4]==bytes([255,255,sid,count+2]) and f!=sent and sum(f[2:])%256==255:
   return {'status':f[4],'data':list(f[5:-1]),'frame_hex':f.hex(),'prefix_hex':bytes(raw[:i]).hex()}
 return None

def icount(fd):
 values=array.array('i',[0]*20)
 try:fcntl.ioctl(fd,0x545d,values,True)
 except OSError as e:return {'unsupported':str(e)}
 return dict(zip(('cts','dsr','rng','dcd','rx','tx','frame','overrun','parity','brk','buf_overrun'),values))

def audit(cadence: bool = False):
 parent=ROOT/'tmp/servo-status-audit';parent.mkdir(parents=True,exist_ok=True)
 p=parent/(("cadence-" if cadence else "readonly-")+datetime.datetime.now().strftime('%Y%m%d-%H%M%S')+f'-{os.getpid()}');p.mkdir();print('Read-only run: '+str(p),flush=True)
 (ROOT/'tmp/standing').mkdir(parents=True,exist_ok=True)
 result={'run':str(p),'servo_register_writes':False,'opcode':2,'phases':[],'boot_id':Path('/proc/sys/kernel/random/boot_id').read_text().strip()}
 ref=s.load_pose('stand');session=s.Session();started=time.monotonic();rows=[];errors=[];faults=[]
 with s.motion_paths()[1].open('a+') as lock:
  fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
  with s.uart_session('/dev/ttyS1',p):
   pre=p/'preflight';pre.mkdir();capture=session.capture(ROOT/'bin','/dev/ttyS1',ref,pre)
   fd=os.open('/dev/ttyS1',os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
   try:
    result['uart_before']=icount(fd)
    with (p/'frames.jsonl').open('w') as log:
     def read(sid,address,count,phase):
      tx=request(sid,address,count);termios.tcflush(fd,termios.TCIFLUSH);t=time.monotonic();assert os.write(fd,tx)==len(tx)
      raw=bytearray();row=None
      while time.monotonic()-t<.05:
       if not select.select([fd],[],[],max(0,.05-(time.monotonic()-t)))[0]:break
       raw.extend(os.read(fd,256));row=decode(raw,sid,count,tx)
       if row or len(raw)>256:break
      row=row or {'error':'no complete checksum-valid expected frame'}
      row.update({'id':sid,'address':address,'count':count,'phase':phase,'tx_hex':tx.hex(),'raw_rx_hex':raw.hex(),'elapsed_ms':round((time.monotonic()-started)*1000,3),'latency_ms':round((time.monotonic()-t)*1000,3)})
      log.write(json.dumps(row,separators=(',',':'))+'\n');rows.append(row)
      if 'error' in row:errors.append(row)
      else:
       d=row['data'];fault=d[25] if (address,count)==(40,31) else d[0] if address==65 else None
       row['fault_register']=fault
       if row['status'] or fault:faults.append(row);log.flush()
       if address==40 and d[0]!=0:raise RuntimeError(f'ID{sid} torque on: read-only audit stopped')
      if len(errors)>10:raise RuntimeError('More than10 invalid frames; read-only audit stopped')
      return row
     phases=([('low_before',5,30),('high',50,30),('low_after',5,30)] if cadence else None)
     patterns=([(name,hz,seconds,[(sid,40,31) for sid in s.IDS]) for name,hz,seconds in phases] if cadence else [
      ('all15_block',25,20,[(sid,40,31) for sid in s.IDS]),
      ('split_knees',100,20,[(sid,a,n) for sid in (13,23) for a,n in ((65,1),(56,2),(40,1),(40,31))]),
      ('all15_status',25,20,[(sid,65,1) for sid in s.IDS])])
     for name,hz,seconds,pattern in patterns:
      phase_start=time.monotonic();mark=len(rows);faultmark=len(faults);errmark=len(errors)
      for rnd in range(hz*seconds):
       for sid,a,n in pattern:
        row=read(sid,a,n,name)
        if row.get('status') or row.get('fault_register'):
         for ra,rn in ((65,1),(56,2),(40,31)):read(sid,ra,rn,name+'_fault_followup')
       log.flush();time.sleep(max(0,phase_start+(rnd+1)/hz-time.monotonic()))
      summary={'phase':name,'requested_hz':hz,'elapsed_seconds':time.monotonic()-phase_start,'frames':len(rows)-mark,'invalid_frames':len(errors)-errmark,'nonzero_frames':len(faults)-faultmark};result['phases'].append(summary);print(json.dumps(summary),flush=True)
    result['uart_after']=icount(fd)
   finally:os.close(fd)
 result.update({'frames':len(rows),'invalid_frames':errors,'nonzero_frames':faults,'elapsed_seconds':time.monotonic()-started,'preflight_all_15_torque_off':True})
 keys=('frame','overrun','parity','brk','buf_overrun','rx','tx')
 if all(k in result['uart_before'] and k in result.get('uart_after',{}) for k in keys):result['uart_counter_delta']={k:result['uart_after'][k]-result['uart_before'][k] for k in keys}
 result['block_ranges']={}
 for sid in s.IDS:
  block=[r['data'] for r in rows if r['id']==sid and r['address']==40 and r['count']==31 and 'data'in r]
  if block:result['block_ranges'][sid]={'position_min':min(d[16]+256*d[17] for d in block),'position_max':max(d[16]+256*d[17] for d in block),'min_voltage_deci_v':min(d[22] for d in block),'max_temperature_c':max(d[23] for d in block),'torque_values':sorted(set(d[0] for d in block))}
 result['frames_sha256']=hashlib.sha256((p/'frames.jsonl').read_bytes()).hexdigest();(p/'summary.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items() if k not in ('block_ranges','invalid_frames','nonzero_frames')}),flush=True)
if __name__=='__main__':
 parser=argparse.ArgumentParser(description=__doc__)
 parser.add_argument('--cadence',action='store_true',help='Compare5/50/5Hz per servo for30seconds each; otherwise block/split/status for20seconds each')
 audit(parser.parse_args().cadence)
