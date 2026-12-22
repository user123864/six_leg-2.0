#!/usr/bin/env python3
"""Bounded LF acceptance client. Default is read-only IK preview; --execute is explicit."""
import argparse
import json
from pathlib import Path
import secrets
import socket
import struct
import time


def rpc(operation,owner,run_id=None,**fields):
    raw=json.dumps(dict(operation=operation,owner=owner,run_id=run_id,**fields),allow_nan=False).encode()
    with socket.create_connection(('127.0.0.1',8768),timeout=10.) as sock:
        sock.sendall(struct.pack('!I',len(raw))+raw)
        def receive(n):
            result=b''
            while len(result)<n:
                part=sock.recv(n-len(result))
                if not part:raise RuntimeError('Backend disconnected')
                result+=part
            return result
        length=struct.unpack('!I',receive(4))[0]
        if not 0<length<=262144:raise RuntimeError('Invalid RPC response length')
        response=json.loads(receive(length))
        if not response.get('success'):raise RuntimeError(response.get('error','RPC failed'))
        return response['data']


def run(args):
    owner=secrets.token_hex(16);run_id=None;report={'execute':args.execute,'time':time.time(),'samples':[]}
    names=['lf_'+k+'_joint' for k in ('coxa','femur','tibia')]
    settings={'leg':'lf','offset_mm':args.offset_mm,'duration_sec':args.duration,
        'return_to_start':True,'kp':[20.,20.,20.],'kd':[.5,.8,.8]}
    try:
        before=rpc('status',owner);report['before']=before
        if before['session']['active'] or not before['session']['disable_confirmed']:
            raise RuntimeError('Require inactive session and all 18 disabled')
        if not before['motion_capabilities'].get('single_leg_supported'):raise RuntimeError('Single leg backend unavailable')
        rows={r['joint']:r for r in before['joints']}
        start=[rows[n]['position_deg'] for n in names]
        if not all(rows[n]['feedback_fresh'] for n in names):raise RuntimeError('LF feedback is stale')
        if not args.execute:
            report['preview']=rpc('leg_preview',owner,settings=settings,start_deg=start)
            print(json.dumps(report['preview']['plan'],ensure_ascii=False),flush=True)
            return
        rpc('reset',owner)
        deadline=time.monotonic()+2.
        while True:
            status=rpc('status',owner)
            if status['session']['estop_fresh'] and not status['session']['estop']:break
            if time.monotonic()>deadline:raise RuntimeError('E-stop reset not observed')
            time.sleep(.05)
        prepared=rpc('leg_prepare',owner,settings=settings);report['prepared']=prepared
        print('LF planned ranges '+json.dumps(prepared['plan']['joint_ranges_deg']),flush=True)
        accepted=rpc('leg_start',owner,prepared_id=prepared['prepared_id']);run_id=accepted['run_id'];report['start']=accepted
        deadline=time.monotonic()+args.duration+6.;last_phase=None
        while time.monotonic()<deadline:
            status=rpc('status',owner,run_id);report['samples'].append(status);session=status['session']
            if session['run_id']!=run_id:raise RuntimeError('Run identity changed')
            if session['phase']!=last_phase:
                print(json.dumps({k:session[k] for k in ('phase','reason','elapsed_sec','disable_confirmed')}),flush=True)
                last_phase=session['phase']
            if not session['active']:
                report['result']=session
                print(json.dumps(session.get('result'),ensure_ascii=False),flush=True)
                break
            time.sleep(.05)
        else:raise RuntimeError('Acceptance client deadline')
    except Exception as exc:
        report['error']=str(exc);print('ERROR: '+str(exc),flush=True)
    finally:
        if args.execute:
            try:
                current=rpc('status',owner,run_id)['session']
                if current['active'] or not current['disable_confirmed'] or not current['estop']:
                    report['stop_ack']=rpc('stop',owner,run_id)
                deadline=time.monotonic()+2.
                while time.monotonic()<deadline:
                    final=rpc('status',owner,run_id);report['final']=final
                    if final['session']['disable_confirmed'] and final['session']['estop']:break
                    time.sleep(.05)
            except Exception as exc:report['final_error']=str(exc)
        path=Path(args.output);path.parent.mkdir(parents=True,exist_ok=True)
        path.write_text(json.dumps(report,allow_nan=False,ensure_ascii=False))
    if report.get('error') or args.execute and not (report.get('result',{}).get('result') or {}).get('passed'):
        return 1
    return 0


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute',action='store_true')
    parser.add_argument('--offset-mm',nargs=3,type=float,default=[3.,-3.,3.])
    parser.add_argument('--duration',type=float,default=6.)
    parser.add_argument('--output',required=True)
    raise SystemExit(run(parser.parse_args()))
