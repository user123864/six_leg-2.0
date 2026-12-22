#!/usr/bin/env python3
"""Single-motor CAN worker + localhost RPC, supervised by the shared ROS e-stop."""
import argparse
import fcntl
import hashlib
import json
import math
from pathlib import Path
import queue
import socketserver
import struct
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool,String
from std_srvs.srv import Trigger
import yaml

from single_motor_can import SingleMotorCAN
from single_motor_core import SingleMotorCore,ACTIVE
from single_leg_core import SingleLegCore,copy_idle_state
from single_leg_can import SingleLegCAN
from leg_motion import LegPlanner,LegPlanningError,leg_settings,LEGS,KINDS
from whole_body_can import WholeBodyCAN
from whole_body_core import WholeBodyCore
from whole_body_motion import BodyPlanner,body_settings,body_config,JOINTS


class Journal:
    def __init__(self,path):
        path.parent.mkdir(parents=True,exist_ok=True)
        self.stream=path.open('x',buffering=1);self.queue=queue.Queue(10000);self.failed=False
        self.thread=threading.Thread(target=self.write,daemon=True);self.thread.start()
    def __call__(self,row):
        if self.failed:raise OSError('Audit log unavailable')
        try:self.queue.put_nowait(row)
        except queue.Full:self.failed=True;raise OSError('Audit queue full')
    def write(self):
        while True:
            row=self.queue.get()
            if row is None:break
            try:self.stream.write(json.dumps(row,allow_nan=False)+'\n')
            except OSError:self.failed=True
        self.stream.close()
    def close(self):
        self.queue.put(None);self.thread.join(3)


class MotorNode(Node):
    def __init__(self,args):
        super().__init__('hexapod_single_motor')
        self.lockfile=Path(args.lock).open('a');fcntl.flock(self.lockfile,fcntl.LOCK_EX|fcntl.LOCK_NB)
        self.profile=yaml.safe_load(Path(args.config).read_text())
        self.core=SingleMotorCore(self.profile);self.lock=threading.RLock();self.exit=threading.Event()
        self.journal=Journal(Path(args.log_dir)/('frames-'+str(time.time_ns())+'.jsonl'))
        self.io=WholeBodyCAN(self.profile,self.journal,json.loads(Path(args.mapping).read_text()))
        self.leg_planner=LegPlanner(self.profile)
        self.body_planner=BodyPlanner(self.profile) if 'whole_body' in self.profile['profile'].get('allowed_control_modes',[]) else None
        self.foot_feedback={'frame':'base_link','feet':{},'error':None}
        self.estop_sub=self.create_subscription(Bool,'/hexapod/estop',self.estop,1)
        self.status_pub=self.create_publisher(String,'/hexapod/single_motor/status',1)
        self.stop_client=self.create_client(Trigger,'/hexapod_software_estop/stop')
        self.reset_client=self.create_client(Trigger,'/hexapod_software_estop/reset')
        self.stop_future=None
        self.create_timer(.02,self.publish_status)
        self.worker=threading.Thread(target=self.control,daemon=True);self.worker.start()
        self.fk_worker=threading.Thread(target=self.update_feet,daemon=True);self.fk_worker.start()

    def estop(self,message):
        with self.lock:self.core.estop_update(message.data,time.monotonic())

    def control(self):
        while not self.exit.is_set():
            cycle_start=time.monotonic();failed=False
            with self.lock:
                # Callbacks can run while this worker is waiting for the lock.
                # A pre-lock timestamp would make a new e-stop look future-dated.
                now=time.monotonic()
                try:
                    if self.journal.failed:self.core.stop('audit_log_failure',now)
                    before=self.core.phase
                    self.core.tick(self.io,now)
                    if self.core.phase!=before:
                        self.journal({'kind':'phase','time_ns':time.time_ns(),'state':self.core.session_status(now)})
                except Exception as error:
                    failed=True
                    self.core.stop('control_io_error: '+str(error),now)
                    # A failed query must never prevent attempted disables.
                    try:
                        self.core.stop_at=self.io.disable_all();self.core.stop_needed=False
                        self.core.stop_monotonic=now
                    except Exception:pass
            self.exit.wait(.1 if failed else max(.001,.01-(time.monotonic()-cycle_start)))

    def publish_status(self):
        with self.lock:
            status=self.core.session_status(time.monotonic())
            status.pop('plan',None)  # The stop interlock does not need a Cartesian preview at 50 Hz.
            if self.count_publishers('/hexapod/estop')!=1:
                self.core.stop('estop_source_not_unique',time.monotonic())
            if self.core.source_stop_needed and (self.stop_future is None or self.stop_future.done()):
                if self.stop_client.service_is_ready():
                    self.stop_future=self.stop_client.call_async(Trigger.Request())
                    self.core.source_stop_needed=False
        self.status_pub.publish(String(data=json.dumps(status)))

    def capture_foot_inputs(self,now):
        positions={};metadata={}
        for leg in LEGS:
            samples=[self.core.samples.get(leg+'_'+kind+'_joint') for kind in KINDS]
            if not all(s and s['status'] in (0,1) and 0<=now-s['received']<=.1 for s in samples):continue
            positions[leg]=[math.degrees(s['position_rad']) for s in samples]
            metadata[leg]={'sampled_at':now,'motor_deg':positions[leg],
                'feedback_age_ms_at_sample':max((now-s['received'])*1000 for s in samples)}
            plan=getattr(self.core,'leg_plan',None)
            if plan and self.core.run_id and plan.leg==leg:
                elapsed=self.core.session_status(now)['elapsed_sec']
                metadata[leg].update(reference_m=plan.sample_foot(elapsed),reference_run_id=self.core.run_id,
                                     reference_elapsed_sec=elapsed)
        return positions,metadata

    def update_feet(self):
        # Geometry runs at display frequency outside the CAN/estop lock.
        while not self.exit.is_set():
            try:
                with self.lock:positions,metadata=self.capture_foot_inputs(time.monotonic())
                feet=self.leg_planner.feedback(positions)
                result={'frame':'base_link','source':'joint_feedback_fk',
                    'feet':{leg:dict(metadata[leg],position_m=q) for leg,q in feet.items()},'error':None}
            except Exception as error:
                result={'frame':'base_link','source':'joint_feedback_fk','feet':{},'error':str(error)}
            with self.lock:self.foot_feedback=result
            self.exit.wait(.5)

    def snapshot(self,owner=None,run_id=None):
        with self.lock:
            now=time.monotonic()
            self.core.heartbeat(owner,run_id,now)
            status=self.core.session_status(now)
            rows=[];errors={}
            for name,m in self.core.motors.items():
                s=self.core.samples.get(name);age=max(0.,(now-s['received'])*1000) if s else None
                fresh=age is not None and age<=100;known=s is not None and s['status'] in (0,1)
                firmware='disabled' if known and s['status']==0 else 'enabled' if known else 'fault' if s else 'unavailable'
                row={'joint':name,'position_frame':'motor','position_deg':__import__('math').degrees(s['position_rad']) if known else None,
                     'velocity_rad_s':s['velocity_rad_s'] if known else None,'torque_nm':s['effort_nm'] if known else None,
                     'driver_output_enabled':s['status']==1 if known else None,'feedback_fresh':fresh,
                     'firmware':{'state':firmware,'last_request':None},
                     'can_health':{'interface':self.io.mapping[m['bus']]['interface'],'interface_ready':True,
                                   'status':'ONLINE' if fresh else 'WARNING' if s else 'WAITING','feedback_age_ms':age}}
                c=getattr(self.core,'last_commands',{}).get(name)
                if c is None and self.core.plan and name==self.core.plan.joint:c=self.core.last_command
                if c:
                    row['controller_command']={k:v for k,v in c.items() if k!='sent'}
                    row['controller_command']['age_ms']=max(0.,(now-c['sent'])*1000)
                rows.append(row)
                if not s:errors[name]='Waiting for motor feedback'
            caps=self.core.capabilities();caps['single_leg_supported']=True
            caps['single_leg_test_legs']=getattr(self,'profile',{}).get('profile',{}).get('single_leg_test_legs',['lf'])
            if getattr(self,'body_planner',None):
                caps.update(whole_body_supported=True,whole_body_limits=body_config(self.profile))
            cached=getattr(self,'foot_feedback',{'frame':'base_link','feet':{},'error':'足端 FK 待更新'})
            foot_feedback={**cached,'feet':{leg:{**{k:v for k,v in row.items() if k!='sampled_at'},
                'age_ms':max(0.,(now-row['sampled_at'])*1000)} for leg,row in cached['feet'].items()}}
            status.setdefault('mode','single_motor')
            return {'source':'socketcan','read_only':False,'position_frame':'motor','joints':rows,'errors':errors,
                    'motion_capabilities':caps,'session':status,'foot_feedback':foot_feedback}

    def source_request(self,reset=False):
        with self.lock:
            if reset and (self.core.phase in ACTIVE or not self.core.disable_confirmed):
                raise ValueError('等待当前会话结束，并确认全部失能后才能复位')
            if not reset:self.core.stop('operator_stop',time.monotonic())
        client=self.reset_client if reset else self.stop_client
        if not client.service_is_ready():raise ValueError('Shared software e-stop service unavailable; local stop remains latched')
        future=client.call_async(Trigger.Request());deadline=time.monotonic()+.7
        while not future.done() and time.monotonic()<deadline:time.sleep(.005)
        if not future.done() or future.result() is None:raise ValueError('Shared software stop acknowledgement timeout')
        response=future.result()
        if not response.success:raise ValueError(response.message)
        return json.loads(response.message)

    def request(self,message):
        operation=message.get('operation');owner=message.get('owner');run_id=message.get('run_id')
        if operation=='status':return self.snapshot(owner,run_id)
        if operation=='stop':return self.source_request()
        if operation=='reset':return self.source_request(True)
        if operation=='estop_status':
            with self.lock:
                if not 0<=time.monotonic()-self.core.estop_at<=.1:raise ValueError('E-stop input expired')
                return {'mode':'software_only','estop':self.core.estop or self.core.local_latch,'motor_disable_confirmed':self.core.disable_confirmed}
        if operation in ('body_preview','body_prepare'):
            if not self.body_planner:raise ValueError('尚未部署整机控制配置')
            settings=body_settings(message['settings'])
            with self.lock:
                if self.core.phase in ACTIVE:raise ValueError('先结束当前运动并确认全部失能')
                start=message['start_deg'] if operation=='body_preview' else [math.degrees(self.core.conditions(n,time.monotonic())) for n in JOINTS]
            plan=self.body_planner.plan(settings,start)
            if operation=='body_preview':return {'preview_only':True,'plan':plan.to_dict()}
            with self.lock:
                candidate=WholeBodyCore(self.profile);copy_idle_state(self.core,candidate)
                result=candidate.prepare_body(owner,plan,time.monotonic());self.core=candidate
                self.journal({'kind':'operator_body_prepare','result':result,'time_ns':time.time_ns()})
            return result
        if operation=='leg_preview':
            with self.lock:
                if self.core.phase in ACTIVE:raise ValueError('运行期间不能计算新的 IK 轨迹')
            try:plan=self.leg_planner.plan(message['settings'],message['start_deg'])
            except LegPlanningError as error:
                with self.lock:self.core.prepared=None
                return error.reply()
            return {'preview_only':True,'plan':plan.to_dict()}
        if operation=='leg_prepare':
            settings=leg_settings(message['settings'])
            with self.lock:
                now=time.monotonic()
                names=[settings['leg']+'_'+kind+'_joint' for kind in ('coxa','femur','tibia')]
                start=[__import__('math').degrees(self.core.conditions(n,now)) for n in names]
            # IK runs outside the CAN/estop lock; it never executes in the control loop.
            try:plan=self.leg_planner.plan(settings,start)
            except LegPlanningError as error:
                with self.lock:self.core.prepared=None
                return error.reply()
            with self.lock:
                candidate=SingleLegCore(self.profile);copy_idle_state(self.core,candidate)
                result=candidate.prepare_leg(owner,plan,time.monotonic());self.core=candidate
                self.journal({'kind':'operator_leg_prepare','result':result,'time_ns':time.time_ns()})
            return result
        with self.lock:
            now=time.monotonic()
            if operation=='prepare':
                if isinstance(self.core,(SingleLegCore,WholeBodyCore)):
                    candidate=SingleMotorCore(self.profile);copy_idle_state(self.core,candidate)
                    result=candidate.prepare(owner,message['joint'],message['settings'],now);self.core=candidate
                else:result=self.core.prepare(owner,message['joint'],message['settings'],now)
            elif operation=='start':
                if isinstance(self.core,(SingleLegCore,WholeBodyCore)):raise ValueError('当前不是单电机预检，请选择对应执行入口')
                result=self.core.start(owner,message['prepared_id'],now)
                self.io.select_motor(self.core.plan.joint)
            elif operation=='leg_start':
                if not isinstance(self.core,SingleLegCore):raise ValueError('尚未完成单腿预检')
                result=self.core.start_leg(owner,message['prepared_id'],now)
                self.io.select_leg(self.core.leg_plan.joints)
            elif operation=='body_start':
                if not isinstance(self.core,WholeBodyCore):raise ValueError('尚未完成整机预检')
                result=self.core.start_body(owner,message['prepared_id'],now);self.io.select_body()
            else:raise ValueError('Unknown operation')
            self.journal({'kind':'operator_'+operation,'owner_sha256':hashlib.sha256(str(owner).encode()).hexdigest(),
                          'result':result,'time_ns':time.time_ns()})
        return result

    def close(self):
        with self.lock:self.core.stop('backend_shutdown',time.monotonic())
        time.sleep(.2);self.exit.set();self.worker.join(1);self.fk_worker.join(2.5)
        try:self.io.close()
        finally:self.journal.close();self.lockfile.close()


def receive_exact(sock,size):
    data=b''
    while len(data)<size:
        part=sock.recv(size-len(data))
        if not part:raise ValueError('Incomplete request')
        data+=part
    return data


class Server(socketserver.ThreadingTCPServer):
    allow_reuse_address=True
    daemon_threads=True


class Handler(socketserver.BaseRequestHandler):
    def handle(self):
        self.request.settimeout(2.)
        try:
            length=struct.unpack('!I',receive_exact(self.request,4))[0]
            if not 0<length<=8192:raise ValueError('Request too large')
            message=json.loads(receive_exact(self.request,length))
            result={'success':True,'data':self.server.node.request(message)}
        except Exception as error:result={'success':False,'error':str(error)}
        raw=json.dumps(result,allow_nan=False).encode()
        try:self.request.sendall(struct.pack('!I',len(raw))+raw)
        except OSError:pass


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--config',required=True);parser.add_argument('--port',type=int,default=8768)
    parser.add_argument('--lock',default='/run/hexapod/single-motor.lock');parser.add_argument('--log-dir',default='/logs')
    parser.add_argument('--mapping',default='/run/hexapod/can-mapping.json')
    args=parser.parse_args();rclpy.init();node=None;server=None
    try:
        node=MotorNode(args);server=Server(('127.0.0.1',args.port),Handler);server.node=node
        thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
        rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if server:server.shutdown();server.server_close()
        if node:node.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
