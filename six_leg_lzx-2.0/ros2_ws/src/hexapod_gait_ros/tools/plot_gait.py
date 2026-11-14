#!/usr/bin/env python3
"""Plot recorded truth; reconstruct foot geometry from ACTUAL q, not targets."""
import argparse
import csv
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from ament_index_python.packages import get_package_share_directory

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('directory', type=Path)
a = p.parse_args()
rows = [json.loads(line) for line in (a.directory/'trajectory.jsonl').read_text().splitlines()]
names = [f'{leg}_{joint}_joint' for leg in ('lf','lm','lr','rf','rm','rr') for joint in ('coxa','femur','tibia')]
model = mujoco.MjModel.from_xml_path(str(Path(get_package_share_directory('hexapod_description'))/'mujoco/hexapod_dynamic.xml'))
data = mujoco.MjData(model)
addresses = [model.jnt_qposadr[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,n)] for n in names]
geoms = [mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,f'{leg}_foot_collision') for leg in ('lf','lm','lr','rf','rm','rr')]
# At most 125 Hz for FK/plots. Record source streams remain unchanged.
rows = rows[::4]
t = np.array([r['sim'] for r in rows]); body = np.array([r['base_position'] for r in rows])
q = np.array([r['q'] for r in rows]); target = np.array([r.get('desired_q',r['q']) for r in rows])
torque = np.array([r['torque'] for r in rows]); feet = []
for r in rows:
    data.qpos[:3] = r['base_position']
    xyzw = r['base_xyzw']; data.qpos[3:7] = [xyzw[3],*xyzw[:3]]
    data.qpos[addresses] = r['q']; mujoco.mj_forward(model,data)
    feet.append(data.geom_xpos[geoms].copy())
feet = np.array(feet)
with (a.directory/'trajectory.csv').open('w') as f:
    w = csv.writer(f)
    w.writerow(['simulation_time_s','phase','base_x_m','base_y_m','base_z_m',*[n+'_actual_rad' for n in names],*[n+'_target_rad' for n in names],*[n+'_actual_Nm' for n in names],*[leg+'_foot_center_world_z_m' for leg in ('lf','lm','lr','rf','rm','rr')]])
    for i,r in enumerate(rows): w.writerow([t[i],r['phase'],*body[i],*q[i],*target[i],*torque[i],*feet[i,:,2]])
fig,axes = plt.subplots(4,1,figsize=(11,10),sharex=True)
axes[0].plot(t,body[:,0]-body[0,0],label='actual base x displacement (m)')
axes[0].plot(t,body[:,2],label='actual base height (m)'); axes[0].legend()
for i,leg in enumerate(('LF','LM','LR','RF','RM','RR')): axes[1].plot(t,feet[:,i,2]-.01,label=leg)
axes[1].set_ylabel('Foot bottom z (m)\nFK of actual state'); axes[1].legend(ncol=6)
axes[2].plot(t,q-target,alpha=.6); axes[2].set_ylabel('18 tracking errors (rad)')
axes[3].plot(t,torque,alpha=.6); axes[3].set_ylabel('18 actuator forces (Nm)'); axes[3].set_xlabel('MuJoCo physics time (s)')
for ax in axes: ax.grid(alpha=.3)
fig.tight_layout(); fig.savefig(a.directory/'trajectory.png',dpi=150); plt.close(fig)
standing = [r for r in rows if r['phase']=='stand' and 'desired_q' in r]
per_joint = []
for i,n in enumerate(names):
    errors = [r['q'][i]-r['desired_q'][i] for r in standing]
    forces = [r['torque'][i] for r in standing]
    per_joint.append(dict(name=n,standing_max_error_rad=max(map(abs,errors)),standing_rms_error_rad=float(np.sqrt(np.mean(np.square(errors)))),standing_min_actual_torque_nm=min(forces),standing_max_actual_torque_nm=max(forces)))
walking = np.array([i for i,r in enumerate(rows) if r['phase']=='walk'],dtype=int)
summary = dict(per_joint=per_joint,foot_geometry_source='mj_forward of recorded actual base pose and joint positions; sphere bottom = center_z - 0.01m; not contact-force measurements')
if len(walking):
    summary['walk_foot_bottom_z_ranges_m'] = {leg:[float(feet[walking,i,2].min()-.01),float(feet[walking,i,2].max()-.01)] for i,leg in enumerate(('LF','LM','LR','RF','RM','RR'))}
(a.directory/'trajectory-analysis.json').write_text(json.dumps(summary,indent=2)+'\n')
print(a.directory/'trajectory.png')
