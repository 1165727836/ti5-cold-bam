"""Offline current-driven MuJoCo rollouts with fixed, auditable data windows."""
from collections import defaultdict
from dataclasses import replace
import hashlib
import math
from pathlib import Path
import numpy as np
import mujoco
from mujoco.rollout import Rollout
from .model import build_model, load_parameters, properties

ROOT=Path(__file__).resolve().parent


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def parameters_from_x(x, base=None):
    # x[0] is J_base minus m*r^2: enforce physical consistency without a penalty.
    base=base or load_parameters(ROOT/'initial_parameters.json')
    if len(x) not in (4,5,6):raise ValueError('Expected [excess,r,Fc,b] with optional Keff and gravity offset')
    excess,r,fc,b=map(float,x[:4])
    gain=float(x[4]) if len(x)>=5 else base.current_to_torque_Nm_A
    offset=float(x[5]) if len(x)==6 else base.gravity_zero_offset_rad
    return replace(base,arm_com_radius_m=r,arm_pivot_inertia_kg_m2=base.arm_mass_kg*r*r+excess,
                   drive_reflected_inertia_kg_m2=0.,coulomb_friction_Nm=fc,viscous_friction_Nm_s_rad=b,
                   current_to_torque_Nm_A=gain,gravity_zero_offset_rad=offset)


class Replay:
    def __init__(self,segments,dt=.001,threads=4,*,base=None):
        self.segments=segments;self.dt=dt
        self.base=base or load_parameters(ROOT/'initial_parameters.json')
        initial=replace(self.base,timestep_s=dt,coulomb_friction_Nm=10.)
        self.models={m:build_model(initial,m) for m in sorted({s['payload_kg'] for s in segments} | {0})}
        self.work=[mujoco.MjData(self.models[0]) for _ in range(threads)]
        self.pool=Rollout(nthread=threads)
        groups=defaultdict(list)
        for s in segments:groups[(s['trajectory'],s['phase'])].append(s)
        self.groups=[]
        for entries in groups.values():
            nstep=max(int(np.ceil(s['t'][-1]/dt)) for s in entries)
            step_t=(np.arange(nstep)+.5)*dt
            ctrl=np.array([np.zeros(nstep) if s['phase']=='release' else self.base.current_to_torque_Nm_A*np.interp(step_t,s['current_t'],s['current']) for s in entries])[:,:,None]
            init=np.array([[0,s['q0'],s['v0']] for s in entries])
            assert mujoco.mj_stateSize(self.models[0],mujoco.mjtState.mjSTATE_FULLPHYSICS)==3
            states=np.empty((len(entries),nstep,3));sensors=np.empty((len(entries),nstep,0))
            self.groups.append((entries,nstep,ctrl,init,states,sensors))

    def close(self):self.pool.close()

    def set_parameters(self,x):
        p=parameters_from_x(x,self.base)
        return self.apply_parameters(p)

    def load_properties(self,p,mass):
        return properties(p,mass)

    def apply_parameters(self,p):
        for mass,m in self.models.items():
            pr=self.load_properties(p,mass);ic=pr['combined_com_inertia_kg_m2']
            m.body_mass[1]=pr['moving_mass_kg']
            m.body_ipos[1,:]=[0,0,-pr['combined_com_radius_m']]
            m.body_inertia[1,:]=[ic,ic,min(.001,ic)]
            delta=p.gravity_zero_offset_rad
            m.body_quat[1,:]=[math.cos(delta/2),0,math.sin(delta/2),0]
            m.dof_armature[0]=0.;m.dof_damping[0]=p.viscous_friction_Nm_s_rad
            m.dof_frictionloss[0]=p.coulomb_friction_Nm
            mujoco.mj_setConst(m,mujoco.MjData(m))
        return p

    def run(self,x):
        p=self.set_parameters(x);pred={}
        gain_ratio=p.current_to_torque_Nm_A/self.base.current_to_torque_Nm_A
        for entries,nstep,ctrl,init,states,sensors in self.groups:
            mm=[self.models[s['payload_kg']] for s in entries]
            # Cached controls stay at the nominal gain. Never scale them in place.
            applied_ctrl=ctrl if gain_ratio==1. else ctrl*gain_ratio
            self.pool.rollout(mm,self.work,init,applied_ctrl,nstep=nstep,state=states,sensordata=sensors,chunk_size=1)
            if not np.isfinite(states).all():raise FloatingPointError('Nonfinite simulation')
            sim_t=np.arange(nstep+1)*self.dt
            for j,s in enumerate(entries):
                if abs(states[j,-1,0]-nstep*self.dt)>self.dt/10:raise FloatingPointError('Rollout time stopped; MuJoCo divergence')
                qq=np.r_[s['q0'],states[j,:,1]];vv=np.r_[s['v0'],states[j,:,2]]
                pred[s['key']]=(np.interp(s['t'],sim_t,qq),np.interp(s['t'],sim_t,vv))
        return pred

    def residual(self,x):
        pred=self.run(x);ntrial=len({(s['payload_kg'],s['trial_id']) for s in self.segments})
        return np.concatenate([(pred[s['key']][0][1:]-s['q'][1:])*np.sqrt(s['trial_weight']/(ntrial*(len(s['t'])-1))) for s in self.segments])


def metrics(segments,pred):
    rows=[]
    for s in segments:
        q,v=pred[s['key']];e=np.degrees(q-s['q']);ev=v-s['v']
        row={k:s[k] for k in ('key','payload_kg','trial_id','role','trajectory','sign','phase','duration_s','trial_weight')}
        row.update(mae_deg=float(np.mean(abs(e))),rmse_deg=float(np.sqrt(np.mean(e*e))),
                   p95_deg=float(np.percentile(abs(e),95)),max_deg=float(abs(e).max()),velocity_rmse_rad_s=float(np.sqrt(np.mean(ev*ev))))
        if s['phase']=='release':
            tail=s['t']>=s['t'][-1]-1
            row.update(real_final_deg=float(np.degrees(np.median(s['q'][tail]))),sim_final_deg=float(np.degrees(np.median(q[tail]))),
                       real_peak_speed=float(abs(s['v']).max()),sim_peak_speed=float(abs(v).max()))
            def stop_time(speed):
                moving=np.flatnonzero(abs(speed)>.015)
                if not len(moving):return 0.
                j=moving[-1]+1
                return float(s['t'][j]) if j<len(speed) and s['t'][-1]-s['t'][j]>=.5 else None
            row.update(real_stop_time_from_replay_start_s=stop_time(s['v']),sim_stop_time_from_replay_start_s=stop_time(v))
        rows.append(row)
    return rows
