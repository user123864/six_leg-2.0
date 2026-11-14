#!/usr/bin/env python3
"""Explicit, disabled-only CAN FD 1M/5M setup. No enable, zero or firmware update."""
import argparse
import ctypes as C
from dataclasses import asdict
from datetime import datetime
import json
from pathlib import Path
import struct
import time
import urllib.error
import urllib.request

from dm4310 import DM4310
from transport import USB2CANFD, DEFAULT_SDK, _Baud

HERE=Path(__file__).resolve().parent
BRIDGE=HERE/'sdk/linux_x86_64/libdm_baud_bridge.so'
TARGET_CODE=9


def read_baud(bus):
    value=_Baud()
    if not bus.lib.dmcan_device_get_channel_baudrate(bus.device,0,C.byref(value)):
        raise OSError('适配器配置读回失败')
    return {name:getattr(value,name) for name,_ in _Baud._fields_}


def set_baud(bus,info):
    bridge=C.CDLL(str(BRIDGE))
    setter=bridge.dm_baud_bridge_set
    setter.argtypes=[C.c_void_p,C.c_void_p,C.c_int,C.c_uint32,C.c_uint32,C.c_float,C.c_float]
    setter.restype=C.c_int
    function=C.cast(bus.lib.dmcan_device_set_channel_baudrate,C.c_void_p)
    if setter(function,bus.device,int(info['canfd']),info['can_baudrate'],info['canfd_baudrate'],info['can_sp'],info['canfd_sp'])!=1:
        raise OSError('适配器速率设置未确认')
    actual=read_baud(bus)
    for key in ('canfd','can_baudrate','canfd_baudrate'):
        if actual[key]!=info[key]:
            raise OSError(f'适配器 {key} 读回不一致：{actual}')
    bus.canfd=bool(actual['canfd']);bus.baud_info=actual
    return actual


def assert_idle():
    opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
    try:
        with opener.open('http://127.0.0.1:8765/api/state',timeout=2) as response:state=json.load(response)
    except urllib.error.URLError:
        return
    if state['phase']!='disconnected':raise ValueError('请先在界面断开电机，避免并发使用 USB')


def write_rate_acknowledged(motor,code):
    # The motor changes rate immediately after its write acknowledgement.
    motor._drain()
    begin=time.monotonic()
    motor.bus.send(0x7FF,struct.pack('<HBBI',motor.motor_id,0x55,35,code))
    while time.monotonic()-begin<.6:
        frame=motor.bus.receive(.01)
        if (frame and frame.received>=begin and frame.can_id==motor.feedback_id
                and frame.data[:4]==struct.pack('<HBB',motor.motor_id,0x55,35)):
            actual=struct.unpack('<I',frame.data[4:])[0]
            if actual!=code:raise OSError(f'写入应答 CAN_BR={actual}，期望 {code}')
            return frame.data.hex()
    raise TimeoutError('未收到改速率应答；未保存 Flash。电机可能已切换，需核对或断电回退')


def save_verified_5m(bus,motor,report):
    if (not bus.canfd or report['CAN_BR_RAM']!=TARGET_CODE
            or report['state_at_new_rate']['status']!=0 or bus.received_fd_count==0):
        raise OSError('新速率或 FD 应答/失能状态未验证，未保存 Flash')
    report['disabled_before_save']=asdict(motor.disable())
    # AA/01 is a Classic-CAN configuration request, also in FD mode.
    report['flash_save_attempted_once']=True
    bus.send(0x7FF,struct.pack('<HBBI',1,0xAA,1,0))
    report['flash_save_sent_once']=True
    time.sleep(.6)
    report['CAN_BR_after_save']=motor.read_register('CAN_BR')
    report['final_state']=asdict(motor.get_state())
    if report['CAN_BR_after_save']!=TARGET_CODE or report['final_state']['status']!=0:
        raise OSError('保存后参数或失能状态未确认；不要重复保存')
    report['power_cycle_verification_required']=True
    report['new_link']='CAN FD arbitration 1000000 / data 5000000, BRS'
    report['save_scope']='Parameter save includes current RAM parameters, including TIMEOUT=2000.'


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sdk',type=Path,default=DEFAULT_SDK)
    parser.add_argument('--canfd',action='store_true',help='当前适配器已为 FD 1M/5M 时使用')
    sub=parser.add_subparsers(dest='action',required=True)
    sub.add_parser('probe',help='只读当前参数、版本与状态')
    sub.add_parser('adapter-test',help='失能状态暂设适配器 FD 1M/5M 并恢复；不改电机')
    prepare=sub.add_parser('prepare-5m',help='显式迁移到 CAN FD 1M/5M，验证新链路后保存一次')
    prepare.add_argument('--save',action='store_true',required=True,help='明确保存参数到 Flash，一次操作')
    save=sub.add_parser('save-5m',help='已经在 5M RAM 工作时，验证并保存一次，不重复改速率')
    save.add_argument('--save',action='store_true',required=True)
    sub.add_parser('adapter-5m',help='电机断电重启后，显式配置适配器 FD 1M/5M，不发电机控制帧')
    args=parser.parse_args()
    if args.action in ('adapter-test','prepare-5m') and args.canfd:parser.error('迁移起点必须为当前经典 CAN 1M')
    if args.action=='save-5m' and not args.canfd:parser.error('save-5m 需要 --canfd')
    assert_idle()
    report={'action':args.action,'motor_enable_sent':False,'firmware_flashed':False}
    path=HERE/'logs'/f'canfd_setup_{datetime.now().strftime("%Y%m%d_%H%M%S_%f")}.json'
    bus=None
    try:
        bus=USB2CANFD(args.sdk,canfd=args.canfd)
        report['adapter_before']=read_baud(bus)
        # adapter-5m sends no motor requests at the old rate after a power cycle.
        if args.action=='adapter-5m':
            info=dict(report['adapter_before'],canfd=True,can_baudrate=1000000,canfd_baudrate=5000000,canfd_sp=.75)
            report['adapter_after']=set_baud(bus,info)
            report['verification_required']='Run --canfd probe; no motor communication verified by this action.'
        else:
            motor=DM4310(bus);initial=motor.get_state();report['initial_state']=asdict(initial)
            if initial.status!=0:raise ValueError('必须先确认状态 0 失能；此工具不会清错或使能')
            report['parameters_before']={k:motor.read_register(k) for k in ('ESC_ID','MST_ID','CTRL_MODE','TIMEOUT','PMAX','VMAX','TMAX','SW_VER','SUB_VER','CAN_BR')}
            if args.action=='adapter-test':
                before=report['adapter_before']
                try:
                    report['adapter_fd_test']=set_baud(bus,dict(before,canfd=True,can_baudrate=1000000,canfd_baudrate=5000000,canfd_sp=.75))
                finally:
                    report['adapter_restored']=set_baud(bus,before)
                report['final_state']=asdict(motor.get_state())
            elif args.action=='prepare-5m':
                p=report['parameters_before']
                version=struct.pack('<I',p['SW_VER']).decode('ascii',errors='replace')
                # The actual motor was read as 5017 / ASCII '4'. Do not apply this
                # mapping blindly to old firmware or other motor families.
                if version!='5017' or p['SUB_VER']!=ord('4') or p['CAN_BR']!=4:
                    raise ValueError(f'固件/迁移起点不匹配：{version}, {p["SUB_VER"]}, CAN_BR={p["CAN_BR"]}')
                report['disabled_before_change']=asdict(motor.disable())
                report['rate_write_ack']=write_rate_acknowledged(motor,TARGET_CODE)
                target=dict(report['adapter_before'],canfd=True,can_baudrate=1000000,canfd_baudrate=5000000,canfd_sp=.75)
                report['adapter_after']=set_baud(bus,target)
                # New configuration session; no device-clock mapping is carried
                # across adapter reconfiguration. No enable has been transmitted.
                motor=DM4310(bus)
                report['CAN_BR_RAM']=motor.read_register('CAN_BR')
                report['state_at_new_rate']=asdict(motor.get_state())
                save_verified_5m(bus,motor,report)
            elif args.action=='save-5m':
                p=report['parameters_before']
                if p['SW_VER']!=int.from_bytes(b'5017','little') or p['SUB_VER']!=ord('4'):
                    raise ValueError('固件与本次验证对象不符，未保存')
                report['CAN_BR_RAM']=p['CAN_BR']
                report['state_at_new_rate']=asdict(motor.get_state())
                save_verified_5m(bus,motor,report)
            else:
                report['final_state']=asdict(motor.get_state())
        report['completed']=True
    except BaseException as error:
        report['error']=repr(error)
        raise
    finally:
        if bus:
            report['received_fd_count']=bus.received_fd_count
            report['received_classic_count']=bus.received_classic_count
            bus.close()
        path.parent.mkdir(parents=True,exist_ok=True)
        path.write_text(json.dumps(report,ensure_ascii=False,indent=2))
        print(json.dumps(report,ensure_ascii=False,indent=2));print('REPORT',path)

if __name__=='__main__':main()
