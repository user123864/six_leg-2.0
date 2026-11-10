#!/usr/bin/env python3
import argparse,ctypes,hashlib,json,platform,sys,time,urllib.request
from dataclasses import asdict
from datetime import datetime
from pathlib import Path
HERE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(HERE))
from control import Config
from driver import Motor
from diagnostics import measure_timing
from dm4310 import DM4310
from transport import USB2CANFD,DEFAULT_SDK,_Baud
parser=argparse.ArgumentParser(description='失能状态只读 100/200 Hz 通信时序检查，不发送使能或写寄存器')
parser.add_argument('--sdk',type=Path,default=DEFAULT_SDK)
parser.add_argument('--canfd',action='store_true',help='当前硬件已配置 CAN FD 1M/5M')
args=parser.parse_args()
sdk_path=args.sdk
opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
try:
 with opener.open('http://127.0.0.1:8765/api/state',timeout=2) as response:ui=json.load(response)
 if ui['phase']!='disconnected':raise RuntimeError('UI must be disconnected before separate diagnostics')
except urllib.error.URLError:pass
path=(HERE/'logs')/('environment_readonly_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
result={'platform':platform.platform(),'python':platform.python_version(),'sdk_path':str(sdk_path),'sdk_sha256':hashlib.sha256(Path(sdk_path).read_bytes()).hexdigest(),'motor_enable_sent':False,'parameters_written':False,'tests':[]}
bus=None
try:
 bus=USB2CANFD(sdk_path,canfd=args.canfd);api=DM4310(bus)
 ver=ctypes.c_uint32();bus.lib.dmcan_get_sdk_version(bus.context,ctypes.byref(ver))
 baud=_Baud();assert bus.lib.dmcan_device_get_channel_baudrate(bus.device,0,ctypes.byref(baud))
 result.update(adapter_version=bus.version,sdk_version_raw=ver.value,channel_baudrate=baud.can_baudrate,channel_canfd=bool(baud.canfd),channel_data_baudrate=baud.canfd_baudrate)
 result['parameters']={name:api.read_register(name) for name in ('ESC_ID','MST_ID','CTRL_MODE','PMAX','VMAX','TMAX','TIMEOUT')}
 result['initial_state']=asdict(api.get_state())
 assert result['initial_state']['status']==0
 motor=Motor(bus,Config())
 for seconds,hz in [(5,100),(8,200)]:
  data=measure_timing(motor,seconds,hz)
  result['tests'].append(data)
  path.write_text(json.dumps(result,ensure_ascii=False,indent=2))
  print(json.dumps({'request_hz':hz,'sent':data['sent_state_requests'],**data['summary']},ensure_ascii=False),flush=True)
 result['final_state']=asdict(api.get_state())
 assert result['final_state']['status']==0
 result['completed']=True
except BaseException as e:
 result['error']=repr(e)
 raise
finally:
 if bus:
  result['received_fd_count']=bus.received_fd_count
  result['received_classic_count']=bus.received_classic_count
  bus.close()
 result['transport_closed']=True
 path.write_text(json.dumps(result,ensure_ascii=False,indent=2))
 print('REPORT',path,flush=True)
