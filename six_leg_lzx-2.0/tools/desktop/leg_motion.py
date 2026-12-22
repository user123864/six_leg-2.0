"""Validated Cartesian IK plans; the production solver is the C++ model library."""
import json
import math
import subprocess

from motor_motion import finite, single_motor_gain_limits

LEGS=('lf','lm','lr','rf','rm','rr')
KINDS=('coxa','femur','tibia')
MAX_FOOT_OFFSET_MM=100.


class LegPlanningError(ValueError):
    """Display-only geometry which must never become a prepared motor plan."""
    def __init__(self,message,diagnostics):
        super().__init__(message);self.diagnostics=diagnostics

    def reply(self):
        return {'planning_failed':True,'preview_only':True,'error':str(self),'diagnostics':self.diagnostics}


def motor_limits(profile,names):
    rows={m['joint']:m for m in profile['motors']}
    return {n:[math.degrees(rows[n]['operating_limits'][k]) for k in ('position_min_rad','position_max_rad')] for n in names}


def geometry_diagnostics(payload,settings,profile,start,failure):
    knots=payload.get('knots',[]);names=[settings['leg']+'_'+k+'_joint' for k in KINDS]
    return {'leg':settings['leg'],'settings':settings,'position_frame':'motor','start_deg':list(start),
        'joints':names,'outbound_deg':payload.get('outbound_deg'),'end_deg':payload.get('end_deg'),
        'motor_limits_deg':motor_limits(profile,names),'complete':(payload.get('validation') or {}).get('complete') is True,
        'last_valid':payload.get('last_valid'),'endpoint_attempt':payload.get('endpoint_attempt'),
        'sample_intervals':payload.get('sample_intervals'),
        'failure':failure,'joint_ranges_deg':{n:[min(k['q'][j] for k in knots),max(k['q'][j] for k in knots)] for j,n in enumerate(names)} if knots else {}}


def leg_settings(value):
    fields={'leg','offset_mm','duration_sec','return_to_start','kp','kd'}
    if not isinstance(value,dict) or set(value)!=fields or value['leg'] not in LEGS:
        raise ValueError('单腿参数或腿名无效')
    if type(value['return_to_start']) is not bool or not finite(value['duration_sec']) or not 1<=value['duration_sec']<=180:
        raise ValueError('单腿时长应为 1～180 秒')
    for key in ('offset_mm','kp','kd'):
        if not isinstance(value[key],list) or len(value[key])!=3 or not all(finite(x) for x in value[key]):
            raise ValueError('足端位移和增益必须各有三个有限数值')
    distance=math.sqrt(sum(x*x for x in value['offset_mm']))
    if not .01<=distance<=MAX_FOOT_OFFSET_MM:
        raise ValueError('单腿足端合成位移长度应为 0.01～100 mm')
    return dict(value)


class LegPlan:
    def __init__(self,payload,settings,profile,start):
        self.settings=leg_settings(settings)
        self.leg=settings['leg'];self.joints=[self.leg+'_'+kind+'_joint' for kind in KINDS]
        self.duration_sec=settings['duration_sec'];self.start_deg=list(start)
        self.payload=payload;self.knots=payload['knots']
        self.motor_limits_deg=motor_limits(profile,self.joints)
        motors={m['joint']:m for m in profile['motors']}
        if payload.get('solver')!='hexapod_model::RobotModel::inverse_kinematics' or payload.get('frame')!='base_link' or payload.get('leg')!=self.leg or len(self.knots)<2:
            raise ValueError('单腿轨迹来源或坐标系不正确')
        if abs(self.knots[0]['t'])>1e-9 or abs(self.knots[-1]['t']-self.duration_sec)>1e-8:
            raise ValueError('单腿轨迹时间范围无效')
        self.dt=self.duration_sec/(len(self.knots)-1)
        required_duration=1.
        for j,name in enumerate(self.joints):
            m=motors[name];lo,hi=(math.degrees(m['operating_limits'][k]) for k in ('position_min_rad','position_max_rad'))
            max_kp,max_kd=single_motor_gain_limits(m)
            if not 0<settings['kp'][j]<=max_kp or not 0<=settings['kd'][j]<=max_kd:
                raise ValueError('单腿增益超过后台预算：'+name)
            cap=math.degrees(m['calibration']['velocity_limit_rad_s'])
            for i,knot in enumerate(self.knots):
                if abs(knot['t']-i*self.dt)>1e-7 or any(not isinstance(knot[k],list) or len(knot[k])!=3 or not all(finite(v) for v in knot[k]) for k in ('q','v','foot_m')):
                    raise ValueError('单腿轨迹点包含非法数值')
                q=knot['q'][j]
                if not lo-1e-8<=q<=hi+1e-8:
                    raise ValueError('单腿轨迹超过机械限位：'+name)
                speed=abs(knot['v'][j])
                if i:speed=max(speed,abs(q-self.knots[i-1]['q'][j])/self.dt)
                if speed>cap+1e-7:
                    required_duration=max(required_duration,self.duration_sec*speed/cap)
            if abs(self.knots[0]['q'][j]-start[j])>1e-4:
                raise ValueError('IK 起点与当前反馈不一致')
            if max(k['q'][j] for k in self.knots)-min(k['q'][j] for k in self.knots)<.05:
                raise ValueError('当前足端位移使 '+name+' 的变化不足 0.05°，请调整 XYZ 位移')
        if required_duration>self.duration_sec+1e-7:
            raise ValueError(f'参考速度超过后台上限；按本轨迹总时长至少需 {math.ceil(required_duration*100)/100:.2f} 秒')

    def sample(self,elapsed):
        elapsed=max(0.,min(self.duration_sec,elapsed))
        index=min(len(self.knots)-2,int(elapsed/self.dt));f=(elapsed-self.knots[index]['t'])/self.dt
        a,b=self.knots[index:index+2]
        q=[a['q'][j]+f*(b['q'][j]-a['q'][j]) for j in range(3)]
        v=[a['v'][j]+f*(b['v'][j]-a['v'][j]) for j in range(3)]
        return q,v

    def sample_foot(self,elapsed):
        elapsed=max(0.,min(self.duration_sec,elapsed))
        index=min(len(self.knots)-2,int(elapsed/self.dt));f=(elapsed-self.knots[index]['t'])/self.dt
        a,b=self.knots[index:index+2]
        return [a['foot_m'][j]+f*(b['foot_m'][j]-a['foot_m'][j]) for j in range(3)]

    def to_dict(self):
        if hasattr(self,'_summary'):return self._summary
        self._summary={'mode':'single_leg','leg':self.leg,'joints':self.joints,'position_frame':'motor',
                'foot_frame':'base_link','solver':self.payload['solver'],'start_deg':self.start_deg,
                'target_deg':self.knots[-1]['q'],'duration_sec':self.duration_sec,
                'outbound_deg':self.sample(self.duration_sec/2 if self.settings['return_to_start'] else self.duration_sec)[0],
                'end_deg':self.knots[-1]['q'],'motor_limits_deg':self.motor_limits_deg,
                'settings':self.settings,'max_ik_error_m':self.payload['max_ik_error_m'],
                'max_jacobian_condition':self.payload['max_jacobian_condition'],
                'foot_start_m':self.knots[0]['foot_m'],
                'foot_outbound_m':[self.knots[0]['foot_m'][j]+self.settings['offset_mm'][j]*.001 for j in range(3)],
                'foot_end_m':self.knots[-1]['foot_m'],
                'joint_ranges_deg':{name:[min(k['q'][j] for k in self.knots),max(k['q'][j] for k in self.knots)] for j,name in enumerate(self.joints)},
                'preview':self.knots[::max(1,(len(self.knots)-1)//40)]}
        return self._summary


class LegPlanner:
    def __init__(self,profile,executable='/opt/hexapod/single_leg_ik',urdf='/opt/hexapod/models/hexapod.urdf'):
        self.profile=profile;self.executable=executable;self.urdf=urdf

    def feedback(self,positions):
        motors={m['joint']:m for m in self.profile['motors']};inputs=[]
        for leg,q in positions.items():
            if leg not in LEGS or len(q)!=3 or not all(finite(x) for x in q):raise ValueError('Invalid FK motor angles')
            rows=[motors[leg+'_'+kind+'_joint'] for kind in KINDS]
            inputs.append({'leg':leg,'start_deg':q,'directions':[m['calibration']['direction'] for m in rows],
                           'zeros_rad':[m['calibration']['motor_zero_rad'] for m in rows]})
        if not inputs:return {}
        result=subprocess.run([self.executable,self.urdf],input=json.dumps({'operation':'fk_batch','legs':inputs}),
                              capture_output=True,text=True,timeout=2.)
        if result.returncode:raise ValueError('足端 FK 计算失败：'+result.stderr.strip()[:180])
        data=json.loads(result.stdout);feet=data.get('feet_m')
        if data.get('frame')!='base_link' or not isinstance(feet,dict) or set(feet)!=set(positions) or any(
                not isinstance(q,list) or len(q)!=3 or not all(finite(x) for x in q) for q in feet.values()):
            raise ValueError('Invalid FK result')
        return feet

    def plan(self,settings,start):
        settings=leg_settings(settings)
        if len(start)!=3 or not all(finite(v) for v in start):raise ValueError('IK 起点需要三个有效角度')
        motors={m['joint']:m for m in self.profile['motors']}
        selected=[motors[settings['leg']+'_'+kind+'_joint'] for kind in KINDS]
        request={**settings,'start_deg':list(start),
            'directions':[m['calibration']['direction'] for m in selected],
            'zeros_rad':[m['calibration']['motor_zero_rad'] for m in selected],
            'lower_deg':[math.degrees(m['operating_limits']['position_min_rad']) for m in selected],
            'upper_deg':[math.degrees(m['operating_limits']['position_max_rad']) for m in selected]}
        result=subprocess.run([self.executable,self.urdf],input=json.dumps(request),capture_output=True,text=True,timeout=8)
        if result.returncode:
            try:payload=json.loads(result.stdout)
            except (ValueError,TypeError):payload={}
            validation=payload.get('validation') or {}
            if result.returncode==2 and validation.get('valid') is False and payload.get('leg')==settings['leg'] and payload.get('solver')=='hexapod_model::RobotModel::inverse_kinematics':
                failure=validation.get('failure') or {};diag=geometry_diagnostics(payload,settings,self.profile,start,failure)
                if failure.get('reason')=='motor_limit':
                    text=f"{failure['joint']} 解算 {failure['angle_deg']:+.3f}°，允许 {failure['lower_deg']:g}°～{failure['upper_deg']:g}°；轨迹 {failure['time_sec']:.3f} s（采样 {failure['sample']}）"
                elif failure.get('reason')=='singularity':
                    condition=failure.get('condition_number');condition_text=f'{condition:.1f}' if finite(condition) else '∞'
                    text=f"轨迹 {failure['time_sec']:.4f} s、采样 {failure['sample']} 处接近奇异点：条件数 {condition_text} 超过 {failure.get('condition_limit',1000):g}，不能继续该路径"
                else:text='逆运动学未完成，尚未算到的终点角度不显示'
                raise LegPlanningError('单腿 IK 预检未通过：'+text,diag)
            raise ValueError('单腿 IK 规划失败：'+result.stderr.strip()[:240])
        payload=json.loads(result.stdout)
        try:return LegPlan(payload,settings,self.profile,start)
        except ValueError as error:
            if (payload.get('validation') or {}).get('valid') is True:
                raise LegPlanningError(str(error),geometry_diagnostics(payload,settings,self.profile,start,{'reason':'trajectory_validation'})) from error
            raise
