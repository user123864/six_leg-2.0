"""Calibrated 18-axis standing and body-relative five-support walking plans."""
import copy
import json
import math
import subprocess
from motor_motion import finite

JOINTS=[leg+'_'+kind+'_joint' for leg in ('lf','lm','lr','rf','rm','rr') for kind in ('coxa','femur','tibia')]
DIRECTIONS={'forward':('前进',[-1.,0.]),'backward':('后退',[1.,0.]),
    'left':('左移',[0.,-1.]),'right':('右移',[0.,1.])}
DEFAULT_BODY={'reference_velocity_rad_s':1.,'actual_velocity_limit_rad_s':2.5,
    'kp_by_type':[20.,20.,20.],'kd_by_type':[.5,.5,.5],
    'effort_by_type_nm':[3.,6.,6.],'stand_deg_by_type':[0.,-35.,110.],
    'stand_deg_by_joint':None,
    'position_tolerance_deg':3.,'tracking_limit_deg':8.,'settle_timeout_sec':3.,
    'priming_cycles':2,'gain_ramp_sec':.15,
    'continuous_effort_nm':3.,'overload_timeout_sec':10.,'execution_enabled':False,'walking_enabled':False}
GAIN_SETS={'original_20_05':{'label':'原程序：Kp 20 / Kd 0.5（默认）','kp_by_type':[20.,20.,20.],'kd_by_type':[.5,.5,.5]},
    'simulation_reference':{'label':'已有仿真参考：Kp 10/80/80，Kd 0.5/1.5/1.0','kp_by_type':[10.,80.,80.],'kd_by_type':[.5,1.5,1.]}}


def body_config(profile):
    data=copy.deepcopy(DEFAULT_BODY);data.update(profile['profile'].get('whole_body',{}))
    if 'whole_body' not in profile['profile'].get('allowed_control_modes',[]):raise ValueError('配置尚未开放整机模式')
    for key in ('kp_by_type','kd_by_type','effort_by_type_nm','stand_deg_by_type'):
        if not isinstance(data[key],list) or len(data[key])!=3 or not all(finite(v) for v in data[key]):raise ValueError('Invalid whole-body '+key)
    if not 0<data['reference_velocity_rad_s']<=2 or not data['reference_velocity_rad_s']<data['actual_velocity_limit_rad_s']<=5:
        raise ValueError('Invalid whole-body velocity budgets')
    if any(not 0<k<=100 for k in data['kp_by_type']) or any(not 0<=k<=3 for k in data['kd_by_type']) or any(not 0<k<=6 for k in data['effort_by_type_nm']):
        raise ValueError('Whole-body gain/torque budgets exceeded')
    if data['stand_deg_by_joint'] is not None and (not isinstance(data['stand_deg_by_joint'],list) or len(data['stand_deg_by_joint'])!=18 or not all(finite(q) for q in data['stand_deg_by_joint'])):
        raise ValueError('Invalid per-joint standing pose')
    if type(data['priming_cycles']) is not int or not 2<=data['priming_cycles']<=10 or not finite(data['gain_ramp_sec']) or not .1<=data['gain_ramp_sec']<=1.:
        raise ValueError('Invalid whole-body gain pickup settings')
    if any(type(data[k]) is not bool for k in ('execution_enabled','walking_enabled')):raise ValueError('Commissioning flags must be boolean')
    for key,lo,hi in (('position_tolerance_deg',.1,3.),('tracking_limit_deg',1.,10.),('settle_timeout_sec',.5,5.),('continuous_effort_nm',.1,3.),('overload_timeout_sec',.1,10.)):
        if not finite(data[key]) or not lo<=data[key]<=hi:raise ValueError('Invalid whole-body '+key)
    return data


def effective_profile(profile):
    p=copy.deepcopy(profile);cfg=body_config(p)
    for m in p['motors']:
        k=('coxa','femur','tibia').index(m['joint'].split('_')[1])
        m['calibration']['velocity_limit_rad_s']=cfg['reference_velocity_rad_s']
        m['calibration']['effort_limit_nm']=cfg['effort_by_type_nm'][k]
        m['operating_limits'].update(kp_max=100.,kd_max=3.)
    p['profile']['single_motor_limits']['actual_velocity_limit_rad_s']=cfg['actual_velocity_limit_rad_s']
    return p


def body_settings(value):
    defaults={'operation':'stand','stand_duration_sec':6.,'period_sec':3.6,'forward_m_s':.01,'direction':'forward','step_height_mm':8.,'cycles':2,'gain_profile':'original_20_05'}
    if not isinstance(value,dict) or set(value)-set(defaults):raise ValueError('Invalid whole-body settings')
    data={**defaults,**value}
    # Keep the existing RPC field name; it is now a nonnegative speed magnitude.
    # A legacy request with negative forward speed means backward travel.
    if finite(data['forward_m_s']) and data['forward_m_s']<0:
        if 'direction' in value:raise ValueError('速度请填写正数，前后左右通过行走方向选择')
        data['direction']='backward';data['forward_m_s']=abs(data['forward_m_s'])
    if not isinstance(data['direction'],str) or data['direction'] not in DIRECTIONS:raise ValueError('行走方向必须为前、后、左、右之一')
    if data['operation'] not in ('stand','stand_walk') or type(data['cycles']) is not int or not 1<=data['cycles']<=8:raise ValueError('Invalid body operation/cycles')
    if not isinstance(data['gain_profile'],str) or data['gain_profile'] not in GAIN_SETS:raise ValueError('Unknown whole-body gain dataset')
    for key,lo,hi in (('stand_duration_sec',4.,60.),('period_sec',2.,8.),('forward_m_s',0.,.04),('step_height_mm',3.,25.)):
        if not finite(data[key]) or not lo<=data[key]<=hi:raise ValueError('Invalid body parameter '+key)
    if data['operation']=='stand_walk' and data['forward_m_s']<=0:raise ValueError('行走速度必须大于 0')
    return data


def body_velocity(settings):
    return [v*settings['forward_m_s'] for v in DIRECTIONS[settings['direction']][1]]


class BodyPlan:
    leg='body'
    joints=JOINTS
    def __init__(self,profile,start,settings,walk=None):
        self.settings=body_settings(settings);self.config=body_config(profile)
        if len(start)!=18 or not all(finite(v) for v in start):raise ValueError('Requires 18 finite motor angles')
        self.start_deg=list(start);self.dt=.01;self.stand_duration_sec=self.settings['stand_duration_sec']
        self.target_deg=list(self.config['stand_deg_by_joint'] or self.config['stand_deg_by_type']*6)
        gains=GAIN_SETS[self.settings['gain_profile']]
        self.kp=gains['kp_by_type']*6;self.kd=gains['kd_by_type']*6
        self.knots=[]
        for i in range(round(self.stand_duration_sec/self.dt)+1):
            t=i*self.dt;u=t/self.stand_duration_sec;s=u**3*(10.-15.*u+6.*u*u);ds=30*u*u*(1-u)**2/self.stand_duration_sec
            self.knots.append({'t':t,'q':[a+(b-a)*s for a,b in zip(start,self.target_deg)],'v':[(b-a)*ds for a,b in zip(start,self.target_deg)]})
        self.walk_start_sec=None;self.walk_drive_end_sec=None;self.max_ik_error_m=0.
        if self.settings['operation']=='stand_walk':
            if not walk or walk.get('gait')!='five_support_wave':raise ValueError('Missing validated C++ wave gait plan')
            expected=body_velocity(self.settings);actual=walk.get('body_velocity_m_s')
            if walk.get('direction')!=self.settings['direction'] or not isinstance(actual,list) or len(actual)!=2 or any(not finite(v) or abs(v-e)>1e-9 for v,e in zip(actual,expected)):
                raise ValueError('后台步态方向与所选方向不一致；请更新方向规划程序后重新预检')
            for i in range(1,301):self.knots.append({'t':self.stand_duration_sec+i*self.dt,'q':self.target_deg[:],'v':[0.]*18})
            self.walk_start_sec=self.stand_duration_sec+3.
            self.walk_drive_end_sec=self.walk_start_sec+walk['drive_end_sec'];self.max_ik_error_m=walk['max_ik_error_m']
            for k in walk['knots'][1:]:self.knots.append({**k,'t':self.walk_start_sec+k['t']})
        self.duration_sec=self.knots[-1]['t'];self.rows={m['joint']:m for m in profile['motors']}
        peak=0.
        for i,k in enumerate(self.knots):
            if abs(k['t']-i*self.dt)>1e-6 or len(k['q'])!=18 or len(k['v'])!=18 or not all(finite(v) for v in k['q']+k['v']):raise ValueError('Invalid 18-axis trajectory')
            for j,name in enumerate(JOINTS):
                row=self.rows[name];op=row['operating_limits'];q=k['q'][j]
                if not math.degrees(op['position_min_rad'])-1e-6<=q<=math.degrees(op['position_max_rad'])+1e-6:
                    raise ValueError(f'{name} 轨迹角度 {q:.2f}° 超出机械限位')
                speed=abs(k['v'][j])*math.pi/180
                if i:speed=max(speed,abs(q-self.knots[i-1]['q'][j])*math.pi/180/self.dt)
                peak=max(peak,speed)
        self.peak_reference_velocity_rad_s=peak
        if peak>self.config['reference_velocity_rad_s']+1e-5:
            advice='延长站立时长' if self.settings['operation']=='stand' else '降低行走速度或抬脚高度，或延长步态周期'
            raise ValueError(f'整机参考速度 {peak:.3f} rad/s 超过 {self.config["reference_velocity_rad_s"]:g}；请'+advice)
        if self.max_ik_error_m>1e-6:raise ValueError('Whole-body IK residual exceeded')

    def sample(self,t):
        t=max(0.,min(t,self.duration_sec));i=min(len(self.knots)-2,int(t/self.dt));f=(t-self.knots[i]['t'])/self.dt
        a,b=self.knots[i:i+2]
        return ([x+(y-x)*f for x,y in zip(a['q'],b['q'])],[x+(y-x)*f for x,y in zip(a['v'],b['v'])])

    def stage(self,t):
        if t<self.stand_duration_sec:return 'standing_transition'
        if self.walk_start_sec is None:return 'standing'
        if t<self.walk_start_sec:return 'standing_verification'
        return 'walking' if t<self.walk_drive_end_sec else 'walking_smooth_stop'

    def to_dict(self):
        if not hasattr(self,'_summary'):
            self._summary={'mode':'whole_body','operation':self.settings['operation'],'joints':JOINTS,'start_deg':self.start_deg,
                'target_deg':self.target_deg,'duration_sec':self.duration_sec,'stand_duration_sec':self.stand_duration_sec,
                'settings':self.settings,'kp':self.kp,'kd':self.kd,'frame':'motor','gait_frame':'base_link',
                'gait':'five_support_wave','max_ik_error_m':self.max_ik_error_m,
                'walk_direction':self.settings['direction'],'body_velocity_m_s':body_velocity(self.settings) if self.settings['operation']=='stand_walk' else [0.,0.],
                'peak_reference_velocity_rad_s':self.peak_reference_velocity_rad_s,'position_tolerance_deg':self.config['position_tolerance_deg'],
                'preview':self.knots[::max(1,len(self.knots)//40)]}
        return self._summary


class BodyPlanner:
    def __init__(self,profile,executable='/opt/hexapod/whole_body_ik',urdf='/opt/hexapod/models/hexapod.urdf'):
        self.profile=profile;self.executable=executable;self.urdf=urdf
    def plan(self,settings,start):
        settings=body_settings(settings);walk=None
        if settings['operation']=='stand_walk':
            cfg=body_config(self.profile);rows={m['joint']:m for m in self.profile['motors']};selected=[rows[n] for n in JOINTS]
            request={**settings,'step_height_m':settings['step_height_mm']*.001,
                'stand_deg':cfg['stand_deg_by_joint'] or cfg['stand_deg_by_type']*6,'directions':[m['calibration']['direction'] for m in selected],
                'zeros_rad':[m['calibration']['motor_zero_rad'] for m in selected],
                'lower_deg':[math.degrees(m['operating_limits']['position_min_rad']) for m in selected],
                'upper_deg':[math.degrees(m['operating_limits']['position_max_rad']) for m in selected]}
            result=subprocess.run([self.executable,self.urdf],input=json.dumps(request),text=True,capture_output=True,timeout=20)
            if result.returncode:raise ValueError('整机步态规划失败：'+result.stderr.strip()[:250])
            walk=json.loads(result.stdout)
        return BodyPlan(self.profile,start,settings,walk)
