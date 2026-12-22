"""Explicit 18-motor sessions, shared stop authority and bounded standing load."""
import math
import secrets
from single_motor_core import SingleMotorCore,ACTIVE
from whole_body_motion import effective_profile,body_config,JOINTS


class WholeBodyCore(SingleMotorCore):
    def __init__(self,profile):
        self.original_profile=profile;self.config=body_config(profile)
        self.normal_caps=SingleMotorCore(profile).capabilities()
        super().__init__(effective_profile(profile))
        self.body_plan=None;self.last_commands={};self.enable_times={};self.settle_counts={};self.settle_stamps={}
        self.stand_verified=False;self.stand_counts={n:0 for n in JOINTS};self.stand_stamps={n:0 for n in JOINTS}
        self.overload_times={n:0. for n in JOINTS};self.hold_started=None
        self.walk_commenced=False

    def prepare_body(self,owner,plan,now):
        if not isinstance(owner,str) or not 16<=len(owner)<=64:raise ValueError('Invalid owner')
        if not self.config['execution_enabled']:raise ValueError('整机实机执行暂未放行：当前先完成软件与支撑启动验收；参考预览可用')
        if plan.settings['operation']=='stand_walk' and not self.config['walking_enabled']:
            raise ValueError('实机步行尚未放行；先完成支撑站立和落地承重验收。参考步态预览可用。')
        for i,n in enumerate(JOINTS):
            q=math.degrees(self.conditions(n,now))
            if abs(q-plan.start_deg[i])>.25:raise ValueError(n+' 在规划期间位置改变，请重新预检')
        token=secrets.token_hex(16);self.prepared={'token':token,'owner':owner,'plan':plan,'expires':now+20.}
        return {'prepared_id':token,'expires_in_sec':20.,'plan':plan.to_dict()}

    def start_body(self,owner,token,now):
        p=self.prepared
        if not p or p['owner']!=owner or p['token']!=token or now>p['expires']:raise ValueError('整机预检失效，请重新预检')
        for i,n in enumerate(JOINTS):
            if abs(math.degrees(self.conditions(n,now))-p['plan'].start_deg[i])>.25:raise ValueError(n+' 在预检后位置改变')
        self.body_plan=p['plan'];self.prepared=None;self.owner=owner;self.run_id=secrets.token_hex(12)
        self.phase='priming';self.reason='operator_started';self.started=self.since=self.last_client=now
        self.last_tick=now;self.prime_count=0;self.last_commands={};self.result=None;self.elapsed_at_stop=0.
        self.disable_confirmed=False;self.enable_times={};self.stand_verified=False;self.hold_started=None
        self.settle_counts={n:0 for n in JOINTS};self.settle_stamps={n:0 for n in JOINTS}
        self.walk_commenced=False
        self.stand_counts={n:0 for n in JOINTS};self.stand_stamps={n:0 for n in JOINTS};self.overload_times={n:0. for n in JOINTS}
        return {'mode':'whole_body','run_id':self.run_id,'plan':self.body_plan.to_dict(),'phase':self.phase}

    def _at_target(self,target,counts,stamps):
        for i,n in enumerate(JOINTS):
            s=self.samples[n]
            if s['received_ns']>stamps[n]:
                stamps[n]=s['received_ns']
                good=abs(math.degrees(s['position_rad'])-target[i])<=self.config['position_tolerance_deg'] and abs(s['velocity_rad_s'])<=.05
                counts[n]=counts[n]+1 if good else 0
        return all(v>=5 for v in counts.values())

    def diagnostics(self,target):
        return {'position_tolerance_deg':self.config['position_tolerance_deg'],
            'joints':{n:{'target_deg':target[i],'actual_deg':math.degrees(self.samples[n]['position_rad']),
                'error_deg':target[i]-math.degrees(self.samples[n]['position_rad'])} for i,n in enumerate(JOINTS)}}

    def tick(self,io,now):
        self.samples.update(io.receive(now));io.query_next();plan=self.body_plan
        dt=0. if self.last_tick is None else max(0.,now-self.last_tick)
        if self.phase in ACTIVE and self.phase!='stopping':
            reason=None
            if self.estop or self.local_latch or not 0<=now-self.estop_at<=.1:reason='estop_or_source_lost'
            elif now-self.last_client>.5:reason='gui_heartbeat_timeout'
            elif dt>.04:reason='control_scheduling_gap'
            elif self.phase!='holding' and now-self.started>plan.duration_sec+5.:reason='session_deadline'
            if reason:self.stop(reason,now)
        self.last_tick=now
        if self.phase=='stopping':
            if self.stop_needed:
                self.stop_at=io.disable_all();self.stop_needed=False;self.stop_monotonic=now;self.last_commands={}
            if self.all_disabled(now,True):
                self.disable_confirmed=True;self.phase='done' if self.result and self.result['passed'] else 'fault' if self.run_id else 'idle'
                if self.result:self.result['disable_confirmed']=True
            elif now-self.stop_monotonic>.3:self.phase='fault';self.reason='disable_confirmation_missing';self.disable_confirmed=False
            return
        if self.phase not in ACTIVE:self.disable_confirmed=self.all_disabled(now,True);return
        for n in JOINTS:
            s=self.samples.get(n);m=self.motors[n]
            if not s or not 0<=now-s['received']<=.1:self.stop('selected_feedback_timeout',now,diagnostics={'joint':n});return
            q=math.degrees(s['position_rad']);lo,hi=self.limits[n]
            checks=(('selected_position_limit',not lo-math.degrees(self.position_tolerance)<=q<=hi+math.degrees(self.position_tolerance)),
                ('selected_velocity_limit',abs(s['velocity_rad_s'])>self.actual_velocity_limit_rad_s),
                ('selected_effort_limit',abs(s['effort_nm'])>m['calibration']['effort_limit_nm']),
                ('selected_temperature_limit',max(s['mos_temp'],s['coil_temp'])>=50))
            for reason,bad in checks:
                if bad:self.stop(reason,now,diagnostics={'joint':n,'position_deg':q,'velocity_rad_s':s['velocity_rad_s'],
                    'feedback_effort_nm':s['effort_nm'],'effort_limit_nm':m['calibration']['effort_limit_nm']});return
            if self.phase not in ('priming','enabling') and s['status']!=1:self.stop('firmware_not_enabled',now,diagnostics={'joint':n});return
            self.overload_times[n]=self.overload_times[n]+dt if abs(s['effort_nm'])>self.config['continuous_effort_nm'] else max(0.,self.overload_times[n]-dt)
            if self.overload_times[n]>self.config['overload_timeout_sec']:
                self.stop('continuous_torque_budget_exceeded',now,diagnostics={'joint':n,'feedback_effort_nm':s['effort_nm']});return
        q=plan.start_deg;v=[0.]*18;factor=0.
        if self.phase=='priming':
            if any(self.samples[n]['status']!=0 for n in JOINTS):self.stop('priming_requires_disabled',now);return
            self.prime_count+=1
        elif self.phase=='enabling':
            if all(self.samples[n]['status']==1 and self.samples[n]['received_ns']>self.enable_times[n] for n in JOINTS):self.phase='ramping';self.since=now
            elif now-self.since>.2:self.stop('enable_confirmation_failed',now);return
        elif self.phase=='ramping':
            f=min(1.,(now-self.since)/self.config['gain_ramp_sec']);factor=f*f*(3-2*f)
            if f>=1:self.phase='moving';self.motion_started=now
        elif self.phase in ('moving','settling','holding'):
            elapsed=max(0.,now-self.motion_started);q,v=plan.sample(elapsed);factor=1.
            if plan.walk_start_sec is not None and elapsed>=plan.stand_duration_sec and not self.walk_commenced:
                self.stand_verified=self._at_target(plan.target_deg,self.stand_counts,self.stand_stamps)
                if elapsed>=plan.walk_start_sec:
                    if not self.stand_verified:
                        self.stop('standing_not_ready_for_walk',now,diagnostics=self.diagnostics(plan.target_deg));return
                    self.walk_commenced=True
            if elapsed>=plan.duration_sec and self.phase!='holding':
                if self.phase!='settling':self.phase='settling';self.since=now
                if self._at_target(plan.target_deg,self.settle_counts,self.settle_stamps):
                    self.phase='holding';self.hold_started=now;self.stand_verified=True;self.reason='standing_reached'
                    self.result={'passed':True,'reason':'standing_reached','run_id':self.run_id,'holding':True,
                        'diagnostics':self.diagnostics(plan.target_deg)}
                elif now-self.since>self.config['settle_timeout_sec']:
                    self.stop('target_not_reached',now,diagnostics=self.diagnostics(plan.target_deg));return
        packets=[]
        for i,n in enumerate(JOINTS):
            p=io.encode(n,q[i],v[i],plan.kp[i]*factor,plan.kd[i]*factor);s=self.samples[n]
            error=q[i]-math.degrees(s['position_rad'])
            demand=p['kp']*(p['position_rad']-s['position_rad'])+p['kd']*(p['velocity_rad_s']-s['velocity_rad_s'])+p['effort_nm']
            if abs(demand)>self.motors[n]['calibration']['effort_limit_nm'] or abs(error)>self.config['tracking_limit_deg']:
                self.stop('predicted_torque_limit' if abs(demand)>self.motors[n]['calibration']['effort_limit_nm'] else 'position_tracking_error',now,
                    diagnostics={'joint':n,'predicted_effort_nm':demand,'effort_limit_nm':self.motors[n]['calibration']['effort_limit_nm'],
                                 'tracking_error_deg':error,'tracking_limit_deg':self.config['tracking_limit_deg']});return
            packets.append((n,p))
        for n,p in packets:
            report=io.send_encoded(n,p);self.last_commands[n]={**report,'source':'controller_command','accepted':True,'sent':now,
                'target_deg':math.degrees(p['position_rad'])}
        if self.phase=='priming' and self.prime_count>=self.config['priming_cycles']:
            self.enable_times={n:io.enable(n) for n in JOINTS};self.phase='enabling';self.since=now

    def session_status(self,now):
        result=super().session_status(now)
        elapsed=max(0.,now-self.motion_started) if self.phase in ('moving','settling','holding') else self.elapsed_at_stop
        result.update(mode='whole_body',joint=None,joints=JOINTS,plan=self.body_plan.to_dict() if self.body_plan else None,
            elapsed_sec=elapsed,duration_sec=self.body_plan.duration_sec if self.body_plan else None,
            stage='standing_hold' if self.phase=='holding' else self.body_plan.stage(elapsed) if self.body_plan else 'idle',
            stand_verified=self.stand_verified)
        return result

    def capabilities(self):
        return {**self.normal_caps,'whole_body_supported':True,'whole_body_limits':self.config}
