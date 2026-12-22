"""Exclusive SocketCAN owner for one selected MIT motor; no register writes."""
import math
from pathlib import Path
import socket
import struct
import sys
import time

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tools/dm4310_single'))
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tools/desktop'))
from motor_motion import single_motor_gain_limits
from protocol import command
from check_slcan_mapping import resolve_mapping,usb_serial
from read_motor_parameters import FRAME,TIMESPEC,read_register


class SingleMotorCAN:
    def __init__(self,profile,journal,mapping=None):
        self.profile=profile;self.rows={m['joint']:m for m in profile['motors']};self.log=journal
        self.mapping=mapping or resolve_mapping({s:profile['buses'][s]['expected_adapter_serial'] for s in ('left','right')})
        self.buses={};self.selected=None;self.query_index=0;self.pending_disable={}
        self.reply={(m['bus'],m['feedback_id']):n for n,m in self.rows.items()}
        for side in ('left','right'):
            a=self.mapping[side]
            if not a['up'] or a['mtu']!=16 or a['speed_selector']!='8':raise ValueError('CAN adapter mapping invalid: '+side)
            expected=profile['buses'][side]['expected_adapter_serial']
            network=Path('/sys/class/net')/a['interface']
            if a['serial']!=expected or usb_serial(Path('/sys'),Path(a['tty']))!=expected or \
                    (network/'type').read_text().strip()!='280' or int((network/'mtu').read_text())!=16 or \
                    not int((network/'flags').read_text().strip(),0)&1:
                raise ValueError('Host mapping no longer matches live USB/CAN devices')
            bus=socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW)
            bus.setsockopt(socket.SOL_SOCKET,getattr(socket,'SO_TIMESTAMPNS',35),1)
            bus.setsockopt(socket.SOL_SOCKET,socket.SO_SNDTIMEO,struct.pack('@ll',0,10000))
            bus.bind((a['interface'],));self.buses[side]=bus
        # The codec has fixed physical scales. Verify them and the existing watchdog before use.
        for name,m in self.rows.items():
            bus=self.buses[m['bus']]
            for rid,expected in ((8,m['command_id']),(7,m['feedback_id']),(9,2000),(10,1),(35,9),(21,12.5),(22,30.),(23,10.)):
                value=read_register(bus,m['command_id'],rid,timeout=.12)
                if value is None or value['value']!=expected:raise ValueError('Register mismatch '+name+' '+str(rid))
        for bus in self.buses.values():bus.setblocking(False)

    def _send(self,name,payload,kind):
        m=self.rows[name]
        if kind=='state':
            if payload!=struct.pack('<HBB4x',m['command_id'],0xCC,0):raise ValueError('Invalid state request')
            identifier=0x7FF
        else:
            identifier=m['command_id']
            if kind=='disable':
                if payload!=b'\xff'*7+b'\xfd':raise ValueError('Invalid disable')
            elif kind=='enable':
                if not self._is_selected(name) or payload!=b'\xff'*7+b'\xfc':raise ValueError('Only selected motor may enable')
            elif kind=='command':
                if not self._is_selected(name) or len(payload)!=8 or payload[:7]==b'\xff'*7:raise ValueError('Only selected MIT commands allowed')
            else:raise ValueError('Operation forbidden')
        sent=time.time_ns()
        self.buses[m['bus']].sendall(FRAME.pack(identifier,8,payload))
        self.log({'kind':kind,'joint':name,'bus':m['bus'],'can_id':identifier,'data':payload.hex(),'time_ns':sent})
        return sent

    def _is_selected(self,name):
        return name==self.selected

    def disable_all(self):
        times={}
        for name in self.rows:
            try:times[name]=self._send(name,b'\xff'*7+b'\xfd','disable')
            except OSError:times[name]=2**63
        self.selected=None
        self.pending_disable=dict(times)
        return times

    def enable(self,name):
        self.selected=name
        return self._send(name,b'\xff'*7+b'\xfc','enable')

    def query_next(self):
        # One motor per bus per 10 ms tick left almost no margin against the
        # 100 ms freshness check (nine motors + receive/control/USB latency).
        # Query two per bus: a complete read-only sweep now takes <=50 ms.
        for _ in range(2):
            index=self.query_index%9;self.query_index+=1
            for side in ('left','right'):
                row=[(n,m) for n,m in self.rows.items() if m['bus']==side][index]
                self._send(row[0],struct.pack('<HBB4x',row[1]['command_id'],0xCC,0),'state')

    def receive(self,now):
        result={};wall=time.time_ns()
        for side,bus in self.buses.items():
            for _ in range(128):
                try:frame,ancillary,flags,_=bus.recvmsg(FRAME.size,128)
                except BlockingIOError:break
                if len(frame)!=FRAME.size or flags&socket.MSG_DONTROUTE:continue
                identifier,length,p=FRAME.unpack(frame);name=self.reply.get((side,identifier))
                if name is None or length!=8:continue
                m=self.rows[name]
                if p[0]&15!=m['command_id'] or p[:2]==struct.pack('<H',m['command_id']) and p[2] in (0x33,0x55,0xAA):continue
                stamp=None
                for level,kind,value in ancillary:
                    if level==socket.SOL_SOCKET and kind==getattr(socket,'SO_TIMESTAMPNS',35) and len(value)>=TIMESPEC.size:
                        sec,ns=TIMESPEC.unpack(value[:TIMESPEC.size]);stamp=sec*10**9+ns
                wall=time.time_ns()
                if stamp is None or not 0<=wall-stamp<=250000000:continue
                scale=lambda v,bits,maximum:(2*v/((1<<bits)-1)-1)*maximum
                result[name]={'status':p[0]>>4,'received_ns':stamp,'received':now-(wall-stamp)/1e9,
                    'position_rad':scale(p[1]<<8|p[2],16,12.5),'velocity_rad_s':scale(p[3]<<4|p[4]>>4,12,30.),
                    'effort_nm':scale((p[4]&15)<<8|p[5],12,10.),'mos_temp':p[6],'coil_temp':p[7],'raw':p.hex()}
                if name in self.pending_disable and stamp>self.pending_disable[name] and result[name]['status']==0:
                    self.log({'kind':'disable_feedback','joint':name,**result[name]})
                    self.pending_disable.pop(name)
                elif self._is_selected(name):
                    self.log({'kind':'feedback','joint':name,**result[name]})
        return result

    def encode(self,name,q_deg,v_deg_s,kp,kd):
        m=self.rows[name];op=m['operating_limits'];c=m['calibration']
        max_kp,max_kd=self.gain_limits(m)
        if not op['position_min_rad']<=math.radians(q_deg)<=op['position_max_rad'] or not 0<=kp<=max_kp or not 0<=kd<=max_kd or abs(math.radians(v_deg_s))>c['velocity_limit_rad_s']+1e-10:raise ValueError('Command exceeds single motor profile')
        raw=bytearray(command(math.radians(q_deg),math.radians(v_deg_s),kp,kd,0.))
        # Zero is between two encoder codes. Keep commands inside the exact supplied interval.
        low=math.ceil((op['position_min_rad']+12.5)/25*65535)
        high=math.floor((op['position_max_rad']+12.5)/25*65535)
        p=max(low,min(high,raw[0]<<8|raw[1]));raw[0],raw[1]=p>>8,p&255
        scale=lambda v,bits,maximum:(2*v/((1<<bits)-1)-1)*maximum
        return {'raw':bytes(raw),'position_rad':scale(p,16,12.5),'velocity_rad_s':scale(raw[2]<<4|raw[3]>>4,12,30.),
                'kp':((raw[3]&15)<<8|raw[4])*500/4095,'kd':(raw[5]<<4|raw[6]>>4)*5/4095,
                'effort_nm':scale((raw[6]&15)<<8|raw[7],12,10.)}

    def gain_limits(self,motor):
        return single_motor_gain_limits(motor)

    def send_command(self,name,q,v,kp,kd):
        self.selected=name
        return self.send_encoded(name,self.encode(name,q,v,kp,kd))

    def send_encoded(self,name,encoded):
        self._send(name,encoded['raw'],'command')
        return {k:v for k,v in encoded.items() if k!='raw'}

    def close(self):
        self.disable_all()
        for bus in self.buses.values():bus.close()
