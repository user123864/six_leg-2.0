"""Finite single-axis sessions. All angles at this boundary use motor coordinates."""
from dataclasses import replace
import math
from pathlib import Path
import secrets
import sys
import time

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tools/desktop'))
from motor_motion import MotionPlan,MotionSettings,single_motor_gain_limits,finite

ACTIVE=('priming','enabling','ramping','moving','settling','holding','stopping')


class SingleMotorCore:
    def __init__(self,profile):
        self.motors={m['joint']:m for m in profile['motors']}
        if len(self.motors)!=18 or not profile['profile'].get('coordinate_alignment_confirmed') or 'single_motor' not in profile['profile'].get('allowed_control_modes',[]):
            raise ValueError('Requires confirmed 18-motor single_motor profile')
        self.limits={n:tuple(math.degrees(m['operating_limits'][k]) for k in ('position_min_rad','position_max_rad')) for n,m in self.motors.items()}
        for motor in self.motors.values():single_motor_gain_limits(motor)
        self.actual_velocity_limit_rad_s=profile['profile'].get('single_motor_limits',{}).get('actual_velocity_limit_rad_s',.2)
        if not finite(self.actual_velocity_limit_rad_s) or not 0<self.actual_velocity_limit_rad_s<=30:
            raise ValueError('实际速度保护阈值必须在 (0,30] rad/s 内')
        self.samples={};self.estop=True;self.estop_at=0.;self.saw_stop=False;self.local_latch=True
        self.phase='stopping';self.reason='startup_disable';self.plan=None;self.prepared=None
        self.owner=None;self.run_id=None;self.last_client=0.;self.since=0.;self.last_tick=None
        self.stop_needed=True;self.stop_at={};self.stop_monotonic=0.;self.disable_confirmed=False
        self.source_stop_needed=True;self.prime_count=0;self.settled=0;self.settle_stamp=0
        self.last_command=None;self.result=None;self.motion_started=0.;self.started=0.
        self.elapsed_at_stop=0.
        self.position_tolerance=25./65535

    def estop_update(self,stopped,now):
        self.estop,self.estop_at=stopped,now
        if stopped:
            self.saw_stop=True;self.local_latch=True
            if self.phase in ACTIVE and self.phase!='stopping':self.stop('emergency_stop',now,latch=False)
        elif self.saw_stop:
            self.local_latch=False

    def stop(self,reason,now,passed=False,latch=True,diagnostics=None):
        if self.phase=='stopping':
            if latch:self.local_latch=True;self.saw_stop=False;self.source_stop_needed=True
            return
        self.elapsed_at_stop=max(0.,now-self.motion_started) if self.phase in ('moving','settling','holding') else 0.
        self.phase='stopping';self.reason=reason;self.stop_needed=True
        self.disable_confirmed=False;self.stop_monotonic=now
        self.result={'passed':passed,'reason':reason,'run_id':self.run_id}
        if diagnostics is not None:self.result['diagnostics']=diagnostics
        self.prepared=None
        if latch:self.local_latch=True;self.saw_stop=False;self.source_stop_needed=True

    def all_disabled(self,now,after_stop=False):
        for name in self.motors:
            s=self.samples.get(name)
            if not s or now-s['received']>.25 or s['status']!=0:return False
            if after_stop and s['received_ns']<=self.stop_at.get(name,2**63):return False
        return True

    def conditions(self,name,now):
        if self.estop or self.local_latch or not 0<=now-self.estop_at<=.1:raise ValueError('软件急停锁定或状态过期；先明确复位')
        if self.phase in ACTIVE:raise ValueError('已有会话运行或正在确认失能')
        if not self.disable_confirmed or not self.all_disabled(now):raise ValueError('需要 18 台新鲜失能反馈')
        s=self.samples[name];m=self.motors[name];lo,hi=(math.radians(x) for x in self.limits[name])
        if not lo-self.position_tolerance<=s['position_rad']<=hi+self.position_tolerance:raise ValueError('所选电机当前位置超出机械限位，不能自动拉回')
        if now-s['received']>.1 or abs(s['velocity_rad_s'])>.1:raise ValueError('所选电机反馈过期或仍在运动')
        if max(s['mos_temp'],s['coil_temp'])>=50:raise ValueError('电机温度超过单轴试验预算')
        return min(hi,max(lo,s['position_rad']))

    def prepare(self,owner,joint,settings,now):
        if joint not in self.motors:raise ValueError('未知电机')
        if not isinstance(owner,str) or not 16<=len(owner)<=64:raise ValueError('Invalid owner session')
        start=math.degrees(self.conditions(joint,now));m=self.motors[joint];c=m['calibration'];op=m['operating_limits']
        settings=MotionSettings.from_dict(settings)
        max_kp,max_kd=single_motor_gain_limits(m)
        if settings.kp<=0 or settings.kp>max_kp or settings.kd<0 or settings.kd>max_kd:raise ValueError(f'单电机预算要求 0<Kp<={max_kp:g}、0<=Kd<={max_kd:g}')
        settings=replace(settings,preview_start_deg=start,speed_limit_deg_s=min(settings.speed_limit_deg_s,math.degrees(c['velocity_limit_rad_s'])))
        plan=MotionPlan.create(joint,settings,self.limits,start)
        token=secrets.token_hex(16)
        self.prepared={'token':token,'owner':owner,'plan':plan,'expires':now+20.,'start_raw':self.samples[joint]['position_rad']}
        return {'prepared_id':token,'plan':plan.to_dict(),'expires_in_sec':20.,'motor_state':'disabled'}

    def start(self,owner,token,now):
        p=self.prepared
        if not p or p['token']!=token or p['owner']!=owner or now>p['expires']:raise ValueError('预检已失效，请重新预检')
        self.conditions(p['plan'].joint,now)
        if abs(self.samples[p['plan'].joint]['position_rad']-p['start_raw'])>math.radians(.25):raise ValueError('预检后电机位置已改变，请重新预检')
        self.plan=p['plan'];self.prepared=None;self.owner=owner;self.run_id=secrets.token_hex(12)
        self.last_client=now;self.started=now;self.since=now;self.phase='priming';self.reason='operator_started'
        self.prime_count=0;self.last_tick=now;self.settled=0;self.settle_stamp=0;self.last_command=None;self.result=None
        self.disable_confirmed=False
        self.elapsed_at_stop=0.
        return {'run_id':self.run_id,'phase':self.phase,'plan':self.plan.to_dict()}

    def heartbeat(self,owner,run_id,now):
        if self.phase in ACTIVE and owner==self.owner and run_id==self.run_id:self.last_client=now

    def capabilities(self):
        gains=[single_motor_gain_limits(m) for m in self.motors.values()]
        return {'version':1,'backend':'single_motor_v1','max_kp':min(kp for kp,kd in gains),'max_kd':min(kd for kp,kd in gains),'max_duration_sec':180.,
                'max_velocity_rad_s':min(m['calibration']['velocity_limit_rad_s'] for m in self.motors.values()),
                'actual_velocity_limit_rad_s':self.actual_velocity_limit_rad_s,
                'max_effort_nm':min(m['calibration']['effort_limit_nm'] for m in self.motors.values()),
                'position_tolerance_deg':math.degrees(self.position_tolerance),'client_lease_sec':.5,
                'single_motor_only':True,'requires_prepare':True}

    def tick(self,io,now):
        self.samples.update(io.receive(now))
        io.query_next()
        active=self.phase in ACTIVE and self.phase!='stopping'
        if active:
            if self.estop or self.local_latch or not 0<=now-self.estop_at<=.1:self.stop('estop_or_source_lost',now)
            elif now-self.last_client>.5:self.stop('gui_heartbeat_timeout',now)
            elif self.last_tick is not None and now-self.last_tick>.04:self.stop('control_scheduling_gap',now)
            elif now-self.started>self.plan.duration_sec+4:self.stop('session_deadline',now)
            elif any(n!=self.plan.joint and (n not in self.samples or now-self.samples[n]['received']>.25 or self.samples[n]['status']!=0) for n in self.motors):self.stop('unselected_motor_not_disabled_or_stale',now)
        self.last_tick=now
        if self.phase=='stopping':
            if self.stop_needed:
                self.stop_at=io.disable_all();self.stop_needed=False;self.stop_monotonic=now;self.last_command=None
            if self.all_disabled(now,True):
                self.disable_confirmed=True
                self.phase='done' if self.result and self.result['passed'] else 'fault' if self.run_id else 'idle'
                if self.result:self.result['disable_confirmed']=True
            elif now-self.stop_monotonic>.3:
                self.phase='fault';self.reason='disable_confirmation_missing';self.disable_confirmed=False
                if self.result:self.result['disable_confirmed']=False
            return
        if self.phase not in ACTIVE:
            self.disable_confirmed=self.all_disabled(now,True)
            return
        name=self.plan.joint;s=self.samples.get(name);m=self.motors[name]
        if not s or now-s['received']>.1:
            self.stop('selected_feedback_timeout',now);return
        lo,hi=(math.radians(v) for v in self.limits[name])
        violations=[]
        if not lo-self.position_tolerance<=s['position_rad']<=hi+self.position_tolerance:violations.append('position')
        if abs(s['velocity_rad_s'])>self.actual_velocity_limit_rad_s:violations.append('velocity')
        if abs(s['effort_nm'])>m['calibration']['effort_limit_nm']:violations.append('effort')
        if max(s['mos_temp'],s['coil_temp'])>=50:violations.append('temperature')
        if violations:
            diagnostics={'joint':name,'position_deg':math.degrees(s['position_rad']),
                'position_min_deg':self.limits[name][0],'position_max_deg':self.limits[name][1],
                'position_tolerance_deg':math.degrees(self.position_tolerance),
                'velocity_rad_s':s['velocity_rad_s'],'velocity_limit_rad_s':self.actual_velocity_limit_rad_s,
                'feedback_effort_nm':s['effort_nm'],'effort_limit_nm':m['calibration']['effort_limit_nm'],
                'mos_temp_c':s['mos_temp'],'coil_temp_c':s['coil_temp'],'temperature_limit_c':50.,
                'feedback_age_ms':max(0.,now-s['received'])*1000,'feedback_received_ns':s['received_ns'],
                'firmware_status':s['status'],'raw_feedback':s.get('raw'),'violations':violations,
                'phase':self.phase,'last_command':dict(self.last_command) if self.last_command else None}
            self.stop('selected_'+violations[0]+'_limit',now,diagnostics=diagnostics)
            return
        if self.phase not in ('priming','enabling') and s['status']!=1:
            self.stop('firmware_not_enabled',now);return
        q=self.plan.start_deg;v=kp=kd=0.
        if self.phase=='priming':
            if s['status']!=0:self.stop('priming_requires_disabled',now);return
            self.prime_count+=1
            if self.prime_count>=6:
                io.send_command(name,q,0.,0.,0.);self.enable_sent=io.enable(name);self.since=now;self.phase='enabling'
                return
        elif self.phase=='enabling':
            if s['status']==1 and s['received_ns']>self.enable_sent:self.phase='ramping';self.since=now
            elif s['status'] not in (0,1) or now-self.since>.15:self.stop('enable_confirmation_failed',now);return
        elif self.phase=='ramping':
            f=min(1.,max(0.,(now-self.since)/.5));a=f*f*(3-2*f);kp=self.plan.kp*a;kd=self.plan.kd*a
            if f>=1:self.phase='moving';self.motion_started=now
        elif self.phase in ('moving','settling'):
            t=max(0.,now-self.motion_started);q,v=self.plan.sample(t);kp=self.plan.kp;kd=self.plan.kd
            if t>=self.plan.duration_sec:
                if self.phase!='settling':self.phase='settling';self.since=now
                if s['received_ns']>self.settle_stamp:
                    self.settle_stamp=s['received_ns']
                    settled=abs(math.degrees(s['position_rad'])-q)<=.3 and abs(s['velocity_rad_s'])<=.05
                    self.settled=self.settled+1 if settled else 0
                if self.settled>=5:self.stop('target_reached',now,passed=True,latch=False);return
                if now-self.since>2:self.stop('target_not_reached',now);return
        # Estimate using the gains/position that the MIT encoder actually represents.
        encoded=io.encode(name,q,v,kp,kd)
        predicted=encoded['kp']*(encoded['position_rad']-s['position_rad'])+encoded['kd']*(encoded['velocity_rad_s']-s['velocity_rad_s'])+encoded['effort_nm']
        error=q-math.degrees(s['position_rad'])
        if abs(predicted)>m['calibration']['effort_limit_nm'] or abs(error)>5.:
            reason='predicted_torque_limit' if abs(predicted)>m['calibration']['effort_limit_nm'] else 'position_tracking_error'
            self.stop(reason,now,diagnostics={'reference_deg':math.degrees(encoded['position_rad']),
                'position_deg':math.degrees(s['position_rad']),'tracking_error_deg':error,
                'predicted_effort_nm':predicted,'feedback_effort_nm':s['effort_nm'],
                'effort_limit_nm':m['calibration']['effort_limit_nm'],'tracking_limit_deg':5.,
                'kp':encoded['kp'],'kd':encoded['kd']})
            return
        report=io.send_encoded(name,encoded)
        self.last_command={**report,'source':'controller_command','accepted':True,'sent':now,
                           'target_deg':math.degrees(encoded['position_rad']),'goal_deg':self.plan.target_deg,
                           'requested_kp':self.plan.kp,'requested_kd':self.plan.kd}

    def session_status(self,now):
        active=self.phase in ACTIVE
        elapsed=max(0.,now-self.motion_started) if self.phase in ('moving','settling') else self.elapsed_at_stop
        return {'backend':'single_motor_v1','phase':self.phase,'reason':self.reason,'active':active,
                'run_id':self.run_id,'joint':self.plan.joint if self.plan else None,
                'plan':self.plan.to_dict() if self.plan else None,
                'elapsed_sec':elapsed,'duration_sec':self.plan.duration_sec if self.plan else None,
                'disable_confirmed':self.disable_confirmed,'result':self.result,
                'estop':self.estop or self.local_latch,'estop_fresh':0<=now-self.estop_at<=.1,
                'estop_age_ms':(now-self.estop_at)*1000 if self.estop_at else None,
                'ready':self.phase not in ACTIVE and self.disable_confirmed and self.all_disabled(now),
                'requires_reset':self.local_latch}
