#!/usr/bin/env python3
"""Free-base MuJoCo test of the real 18-axis session and MIT codec; no CAN/ROS."""
import argparse
import json
import math
import sys
from pathlib import Path
from collections import deque
import numpy as np
import mujoco
import yaml

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'scripts/deployment'),str(ROOT/'tools/desktop'),str(ROOT/'ros2_ws/src/hexapod_gait/tools')]
from whole_body_motion import BodyPlan,JOINTS,effective_profile
from whole_body_core import WholeBodyCore
from whole_body_can import BodyCodec
from analyze_standup import initial_height
from ground_geometry import visual_meshes


def restore_plan(profile,export):
    s=export['summary'];p=BodyPlan.__new__(BodyPlan)
    p.settings=s['settings'];p.config=export['config'];p.start_deg=s['start_deg'];p.target_deg=s['target_deg'];p.kp=s['kp'];p.kd=s['kd']
    p.dt=.01;p.knots=export['knots'];p.duration_sec=s['duration_sec'];p.stand_duration_sec=s['stand_duration_sec']
    p.walk_start_sec=p.stand_duration_sec+3. if p.settings['operation']=='stand_walk' else None
    p.walk_drive_end_sec=p.walk_start_sec+1.+p.settings['cycles']*p.settings['period_sec'] if p.walk_start_sec else None
    p.max_ik_error_m=s['max_ik_error_m'];p.peak_reference_velocity_rad_s=s['peak_reference_velocity_rad_s'];p._summary=s
    return p


class Plant:
    def __init__(self,profile,model,data,delay):
        self.model=model;self.data=data;self.profile=profile;self.delay=delay;self.now=100.
        self.rows={m['joint']:m for m in effective_profile(profile)['motors']};self.codec=BodyCodec.__new__(BodyCodec);self.codec.rows=self.rows
        self.qi=np.array([model.jnt_qposadr[model.joint(n).id] for n in JOINTS]);self.vi=np.array([model.jnt_dofadr[model.joint(n).id] for n in JOINTS])
        self.ai=np.array([model.actuator(n+'_motor').id for n in JOINTS]);self.signs=np.array([self.rows[n]['calibration']['direction'] for n in JOINTS])
        self.zeros=np.array([self.rows[n]['calibration']['motor_zero_rad'] for n in JOINTS]);self.enabled=set();self.commands={};self.history=deque(maxlen=100)
        self.enables=[];self.disables=0;self.demand_peak=np.zeros(18);self.actual_peak=np.zeros(18)
    def capture(self,now):
        self.now=now;q=self.data.qpos[self.qi]*self.signs+self.zeros;v=self.data.qvel[self.vi]*self.signs
        tau=self.data.actuator_force[self.ai]*self.signs
        # Same fixed PMAX/VMAX/TMAX and wire quantization as the checked hardware.
        quant=lambda x,bits,cap:(2*np.floor((np.clip(x,-cap,cap)+cap)/(2*cap)*((1<<bits)-1))/((1<<bits)-1)-1)*cap
        q,v,tau=quant(q,16,12.5),quant(v,12,30.),quant(tau,12,10.)
        self.history.append((now,{n:{'position_rad':float(q[i]),'velocity_rad_s':float(v[i]),'effort_nm':float(tau[i]),
            'status':int(n in self.enabled),'mos_temp':25,'coil_temp':25} for i,n in enumerate(JOINTS)}))
    def receive(self,now):
        self.now=now;eligible=[r for r in self.history if r[0]<=now-self.delay+1e-8];stamp,rows=eligible[-1] if eligible else self.history[0]
        return {n:{**r,'received':stamp,'received_ns':round(stamp*1e9)} for n,r in rows.items()}
    def query_next(self):pass
    def encode(self,*args):return self.codec.encode(*args)
    def send_encoded(self,n,p):self.commands[n]=p;return {k:v for k,v in p.items() if k!='raw'}
    def enable(self,n):self.enabled.add(n);self.enables.append(n);return round(self.now*1e9)
    def disable_all(self):self.disables+=1;self.enabled.clear();return {n:round(self.now*1e9) for n in JOINTS}
    def physics(self):
        for i,n in enumerate(JOINTS):
            p=self.commands.get(n);tau=0.
            if n in self.enabled and p:
                q=self.data.qpos[self.qi[i]]*self.signs[i]+self.zeros[i];v=self.data.qvel[self.vi[i]]*self.signs[i]
                tau=(p['kp']*(p['position_rad']-q)+p['kd']*(p['velocity_rad_s']-v)+p['effort_nm'])*self.signs[i]
            self.demand_peak[i]=max(self.demand_peak[i],abs(tau));self.data.ctrl[self.ai[i]]=tau
        # Original MJCF actuator +/-7 Nm, not artificially clipped to software budget.
        mujoco.mj_step(self.model,self.data);self.actual_peak=np.maximum(self.actual_peak,np.abs(self.data.actuator_force[self.ai]))


def main():
    a=argparse.ArgumentParser();a.add_argument('--plan',type=Path,required=True);a.add_argument('--profile',type=Path,required=True)
    a.add_argument('--output',type=Path,required=True);a.add_argument('--delay',type=float,default=.01);args=a.parse_args()
    profile=yaml.safe_load(args.profile.read_text());plan=restore_plan(profile,json.loads(args.plan.read_text()))
    profile['profile']['whole_body'].update(execution_enabled=True,walking_enabled=True)  # Synthetic plant only; never writes physical profile.
    model=mujoco.MjModel.from_xml_path(str(ROOT/'ros2_ws/src/hexapod_description/mujoco/hexapod_dynamic.xml'));model.opt.timestep=.001
    data=mujoco.MjData(model);plant=Plant(profile,model,data,args.delay)
    data.qpos[plant.qi]=(np.radians(plan.start_deg)-plant.zeros)/plant.signs;data.qpos[:3]=0.;mujoco.mj_forward(model,data)
    lowest=min(float(np.min(r['vertices']@data.geom_xmat[r['geom']].reshape(3,3)[2]+data.geom_xpos[r['geom'],2])) for r in visual_meshes(model))
    data.qpos[2]=-lowest+.0001;mujoco.mj_forward(model,data);fixture_pose=data.qpos[:7].copy();fixture=True
    core=WholeBodyCore(profile);owner='simulation-owner-only-20261210'
    for k in range(4):
        now=100.+k*.01;plant.capture(now);core.estop_update(True,now);core.tick(plant,now)
    now=100.04;plant.capture(now);core.estop_update(False,now);core.tick(plant,now)
    prepared=core.prepare_body(owner,plan,now);core.start_body(owner,prepared['prepared_id'],now)
    records=[];phases=[];lastphase=None;max_tilt=0.;walk_start_position=None;end_base=None
    steps=math.ceil((plan.duration_sec+5.)/model.opt.timestep)
    for k in range(steps):
        now=100.05+k*model.opt.timestep
        if k%10==0:
            plant.capture(now);core.estop_update(False,now);core.heartbeat(owner,core.run_id,now);core.tick(plant,now)
            status=core.session_status(now)
            if core.phase!=lastphase:phases.append({'time':now-100.,'phase':core.phase,'reason':core.reason});lastphase=core.phase
            q=data.qpos[plant.qi];ref,_=plan.sample(status['elapsed_sec'])
            tilt=float(np.degrees(np.arccos(np.clip(data.xmat[model.body('base_link').id,8],-1,1))));max_tilt=max(max_tilt,tilt)
            records.append({'time':now-100.,'phase':core.phase,'stage':status['stage'],'base':data.qpos[:3].tolist(),
                'tilt_deg':tilt,'motor_deg':np.degrees(q*plant.signs+plant.zeros).tolist(),'reference_deg':ref,
                'effort_nm':(data.actuator_force[plant.ai]*plant.signs).tolist()})
            if plan.walk_start_sec and status['elapsed_sec']>=plan.walk_start_sec and walk_start_position is None:walk_start_position=data.qpos[:3].copy()
            if core.phase in ('fault','done'):break
            if core.phase=='holding' and now-core.hold_started>1.:end_base=data.qpos[:3].copy();break
        plant.physics()
        if fixture:
            # Mechanical body support during zero-gain priming and gain pickup.
            # Release only after the real session reports full gain/moving.
            data.qpos[:7]=fixture_pose;data.qvel[:6]=0.;mujoco.mj_forward(model,data)
            if core.phase in ('moving','settling','holding'):fixture=False
    displacement=float(-(end_base[0]-walk_start_position[0])) if end_base is not None and walk_start_position is not None else 0.
    passed=core.phase=='holding' and max_tilt<5. and data.qpos[2]>.12 and (plan.settings['operation']=='stand' or displacement>.015)
    result={'passed':passed,'operation':plan.settings['operation'],'phase':core.phase,'reason':core.reason,'result':core.result,
        'max_tilt_deg':max_tilt,'final_height_m':float(data.qpos[2]),'operator_forward_displacement_m':displacement,
        'peak_actual_effort_nm':float(plant.actual_peak.max()),'peak_demand_nm':float(plant.demand_peak.max()),
        'phases':phases,'feedback_delay_sec':args.delay,'joint_enable_count':len(plant.enables),
        'initial_fixture':'body held until gain pickup complete; joint motion remains physical',
        'caveats':['Synthetic nominal temperatures, no electrical/thermal plant','No inter-leg collision model','Body-relative open-loop gait; no physical IMU/odometry claimed']}
    args.output.mkdir(parents=True,exist_ok=True);(args.output/'summary.json').write_text(json.dumps(result,indent=2));(args.output/'trace.json').write_text(json.dumps(records))
    print(json.dumps(result),flush=True)
    return 0 if passed else 1


if __name__=='__main__':raise SystemExit(main())
