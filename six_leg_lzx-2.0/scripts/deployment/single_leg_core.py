"""Synchronized IK leg session, sharing the existing stop/lease authority."""
import math
import secrets

from single_motor_core import SingleMotorCore,ACTIVE


def copy_idle_state(source,target):
    if source.phase in ACTIVE or not source.disable_confirmed:raise ValueError('请先停止并确认全部失能')
    for key in ('estop','estop_at','saw_stop','local_latch','source_stop_needed','disable_confirmed','stop_at','stop_monotonic'):
        setattr(target,key,getattr(source,key))
    target.samples=source.samples
    target.phase='idle';target.stop_needed=False


class SingleLegCore(SingleMotorCore):
    def __init__(self,profile):
        super().__init__(profile)
        if 'single_leg' not in profile['profile'].get('allowed_control_modes',[]):raise ValueError('配置尚未允许单腿模式')
        self.profile_legs=profile['profile'].get('single_leg_test_legs',['lf'])
        self.leg_plan=None;self.last_commands={};self.enable_times={};self.settle_counts={};self.settle_stamps={}

    def prepare_leg(self,owner,plan,now):
        if not isinstance(owner,str) or not 16<=len(owner)<=64:raise ValueError('Invalid owner session')
        if plan.leg not in self.profile_legs:raise ValueError('当前只开放已选择的单腿测试')
        for index,name in enumerate(plan.joints):
            q=math.degrees(self.conditions(name,now))
            if abs(q-plan.start_deg[index])>.25:raise ValueError('IK 规划期间位置已改变，请重新预检')
        token=secrets.token_hex(16)
        self.prepared={'token':token,'owner':owner,'plan':plan,'expires':now+20.}
        return {'prepared_id':token,'expires_in_sec':20.,'plan':plan.to_dict()}

    def start_leg(self,owner,token,now):
        p=self.prepared
        if not p or p['owner']!=owner or p['token']!=token or now>p['expires']:raise ValueError('单腿预检失效，请重新预检')
        plan=p['plan']
        for j,name in enumerate(plan.joints):
            q=math.degrees(self.conditions(name,now))
            if abs(q-plan.start_deg[j])>.25:raise ValueError('预检后关节位置已改变，请重新预检')
        self.leg_plan=plan;self.prepared=None;self.owner=owner;self.run_id=secrets.token_hex(12)
        self.last_client=now;self.started=now;self.since=now;self.last_tick=now;self.phase='priming'
        self.reason='operator_started';self.prime_count=0;self.last_commands={};self.result=None
        self.disable_confirmed=False;self.elapsed_at_stop=0.;self.enable_times={};self.settle_counts={n:0 for n in plan.joints};self.settle_stamps={n:0 for n in plan.joints}
        self.observed_ranges={n:[plan.start_deg[j],plan.start_deg[j]] for j,n in enumerate(plan.joints)}
        self.reference_excursion={n:max((k['q'][j]-plan.start_deg[j] for k in plan.knots),key=abs) for j,n in enumerate(plan.joints)}
        self.observed_projection={n:0. for n in plan.joints}
        return {'run_id':self.run_id,'phase':self.phase,'plan':plan.to_dict(),'mode':'single_leg'}

    def capabilities(self):
        result=super().capabilities();result.update(single_motor_only=False,single_leg_supported=True)
        return result

    def tick(self,io,now):
        self.samples.update(io.receive(now));io.query_next()
        active=self.phase in ACTIVE and self.phase!='stopping'
        selected=set(self.leg_plan.joints) if self.leg_plan else set()
        if active:
            if self.estop or self.local_latch or not 0<=now-self.estop_at<=.1:self.stop('estop_or_source_lost',now)
            elif now-self.last_client>.5:self.stop('gui_heartbeat_timeout',now)
            elif self.last_tick is not None and now-self.last_tick>.04:self.stop('control_scheduling_gap',now)
            elif now-self.started>self.leg_plan.duration_sec+4:self.stop('session_deadline',now)
            elif any(n not in self.samples or now-self.samples[n]['received']>.25 or self.samples[n]['status']!=0 for n in self.motors if n not in selected):self.stop('unselected_motor_not_disabled_or_stale',now)
        self.last_tick=now
        if self.phase=='stopping':
            if self.stop_needed:
                self.stop_at=io.disable_all();self.stop_needed=False;self.stop_monotonic=now;self.last_commands={}
            if self.all_disabled(now,True):
                self.disable_confirmed=True;self.phase='done' if self.result and self.result['passed'] else 'fault' if self.run_id else 'idle'
                if self.result:self.result['disable_confirmed']=True
            elif now-self.stop_monotonic>.3:
                self.phase='fault';self.reason='disable_confirmation_missing';self.disable_confirmed=False
            return
        if self.phase not in ACTIVE:
            self.disable_confirmed=self.all_disabled(now,True);return
        plan=self.leg_plan
        for name in plan.joints:
            s=self.samples.get(name);m=self.motors[name]
            if not s or now-s['received']>.1:self.stop('selected_feedback_timeout',now,diagnostics={'joint':name});return
            q=math.degrees(s['position_rad']);lo,hi=self.limits[name]
            checks=(('selected_position_limit',not lo-math.degrees(self.position_tolerance)<=q<=hi+math.degrees(self.position_tolerance)),
                    ('selected_velocity_limit',abs(s['velocity_rad_s'])>self.actual_velocity_limit_rad_s),
                    ('selected_effort_limit',abs(s['effort_nm'])>m['calibration']['effort_limit_nm']),
                    ('selected_temperature_limit',max(s['mos_temp'],s['coil_temp'])>=50))
            for reason,bad in checks:
                if bad:
                    self.stop(reason,now,diagnostics={'joint':name,'position_deg':q,'position_min_deg':lo,'position_max_deg':hi,
                        'velocity_rad_s':s['velocity_rad_s'],'velocity_limit_rad_s':self.actual_velocity_limit_rad_s,
                        'feedback_effort_nm':s['effort_nm'],'effort_limit_nm':m['calibration']['effort_limit_nm'],
                        'mos_temp_c':s['mos_temp'],'coil_temp_c':s['coil_temp'],'temperature_limit_c':50.})
                    return
            if self.phase not in ('priming','enabling') and s['status']!=1:self.stop('firmware_not_enabled',now,diagnostics={'joint':name});return
        q=plan.start_deg;v=[0.,0.,0.];factor=0.
        if self.phase=='priming':
            if any(self.samples[n]['status']!=0 for n in plan.joints):self.stop('priming_requires_disabled',now);return
            self.prime_count+=1
        elif self.phase=='enabling':
            if all(self.samples[n]['status']==1 and self.samples[n]['received_ns']>self.enable_times[n] for n in plan.joints):
                self.phase='ramping';self.since=now
            elif now-self.since>.15:self.stop('enable_confirmation_failed',now);return
        elif self.phase=='ramping':
            f=min(1.,max(0.,(now-self.since)/.5));factor=f*f*(3-2*f)
            if f>=1:self.phase='moving';self.motion_started=now
        elif self.phase in ('moving','settling'):
            elapsed=max(0.,now-self.motion_started);q,v=plan.sample(elapsed);factor=1.
            for n in plan.joints:
                actual=math.degrees(self.samples[n]['position_rad'])
                self.observed_ranges[n][0]=min(self.observed_ranges[n][0],actual)
                self.observed_ranges[n][1]=max(self.observed_ranges[n][1],actual)
                j=plan.joints.index(n);direction=1. if self.reference_excursion[n]>=0 else -1.
                self.observed_projection[n]=max(self.observed_projection[n],direction*(actual-plan.start_deg[j]))
            if elapsed>=plan.duration_sec:
                if self.phase!='settling':self.phase='settling';self.since=now
                for j,n in enumerate(plan.joints):
                    s=self.samples[n]
                    if s['received_ns']>self.settle_stamps[n]:
                        self.settle_stamps[n]=s['received_ns']
                        okay=abs(math.degrees(s['position_rad'])-q[j])<=.3 and abs(s['velocity_rad_s'])<=.05
                        self.settle_counts[n]=self.settle_counts[n]+1 if okay else 0
                if all(x>=5 for x in self.settle_counts.values()):
                    reference=plan.to_dict()['joint_ranges_deg']
                    observed=dict(self.observed_projection)
                    needed={n:max(.0438,(b[1]-b[0])*.5) for n,b in reference.items()}
                    good=all(observed[n]>=needed[n] for n in plan.joints)
                    self.stop('target_reached' if good else 'leg_motion_not_observed',now,passed=good,latch=not good,
                              diagnostics={'observed_excursion_deg':observed,'required_excursion_deg':needed})
                    return
                if now-self.since>2:
                    self.stop('target_not_reached',now,diagnostics={
                        'settle_timeout_sec':2.,'position_tolerance_deg':.3,'velocity_tolerance_rad_s':.05,
                        'joints':{n:{'target_deg':q[j],'actual_deg':math.degrees(self.samples[n]['position_rad']),
                            'error_deg':q[j]-math.degrees(self.samples[n]['position_rad']),
                            'velocity_rad_s':self.samples[n]['velocity_rad_s'],
                            'settled_samples':self.settle_counts[n],
                            'observed_excursion_deg':self.observed_projection[n]}
                            for j,n in enumerate(plan.joints)}})
                    return
        encoded=[]
        for j,n in enumerate(plan.joints):
            packet=io.encode(n,q[j],v[j],plan.settings['kp'][j]*factor,plan.settings['kd'][j]*factor)
            s=self.samples[n];error=q[j]-math.degrees(s['position_rad'])
            predicted=packet['kp']*(packet['position_rad']-s['position_rad'])+packet['kd']*(packet['velocity_rad_s']-s['velocity_rad_s'])+packet['effort_nm']
            if abs(predicted)>self.motors[n]['calibration']['effort_limit_nm'] or abs(error)>5.:
                reason='predicted_torque_limit' if abs(predicted)>self.motors[n]['calibration']['effort_limit_nm'] else 'position_tracking_error'
                self.stop(reason,now,diagnostics={'joint':n,'tracking_error_deg':error,'tracking_limit_deg':5.,
                    'predicted_effort_nm':predicted,'effort_limit_nm':self.motors[n]['calibration']['effort_limit_nm']})
                return
            encoded.append((n,packet))
        # Validate all three before sending any, then use one common trajectory time.
        for n,packet in encoded:
            report=io.send_encoded(n,packet)
            self.last_commands[n]={**report,'source':'controller_command','accepted':True,'sent':now,'target_deg':math.degrees(packet['position_rad'])}
        if self.phase=='priming' and self.prime_count>=6:
            self.enable_times={n:io.enable(n) for n in plan.joints};self.since=now;self.phase='enabling'

    def session_status(self,now):
        result=super().session_status(now)
        result.update(mode='single_leg',leg=self.leg_plan.leg if self.leg_plan else None,
            joints=self.leg_plan.joints if self.leg_plan else [],plan=self.leg_plan.to_dict() if self.leg_plan else None,
            duration_sec=self.leg_plan.duration_sec if self.leg_plan else None,
            joint=None)
        return result
