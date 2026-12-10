"""Offline cold BAM identification in output-joint base parameters."""
import argparse
import csv
import json
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco
import numpy as np
import scipy
from scipy.optimize import differential_evolution, least_squares, lsq_linear, minimize, minimize_scalar
from scipy.signal import savgol_filter

from motor_lab.bam_sim_lab.model import Parameters, model_xml, properties
from motor_lab.bam_sim_lab.replay import Replay, metrics, sha
from motor_lab.bam_sim_lab.metrics import aggregate as aggregate_errors
from .review import load_segments


KEYS = ('J0_kg_m2', 'H_kg_m', 'Fc_Nm', 'b_Nm_s_rad', 'Keff_Nm_A', 'delta_rad')
DEFAULT_PLATES = {'3': 0.0041625, '6': 0.0041625}


def save_json(path, obj):
    path.write_text(json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False) + '\n')


def save_csv(path, rows):
    with path.open('w', newline='', encoding='utf-8-sig') as f:
        writer = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
        writer.writeheader()
        writer.writerows(rows)


def equivalent_body(x, base):
    j, h, fc, b, k, delta = x
    # Numerical carrier of H and J0. It contributes J0/2 from m*r² and
    # J0/2 from its centroidal inertia. Its mass and radius are not estimates.
    return replace(base, arm_mass_kg=2*h*h/j, arm_com_radius_m=j/(2*h),
                   arm_pivot_inertia_kg_m2=j, drive_reflected_inertia_kg_m2=0.,
                   coulomb_friction_Nm=fc, viscous_friction_Nm_s_rad=b,
                   current_to_torque_Nm_A=k, gravity_zero_offset_rad=delta)


class MomentReplay(Replay):
    def __init__(self, segments, base, plate, dt):
        self.plate = plate
        super().__init__(segments, dt=dt, threads=2, base=base)

    def load_properties(self, p, mass):
        return properties(replace(p, payload_centroid_inertia_per_kg_m2=self.plate[mass]), mass)

    def set_parameters(self, x):
        return self.apply_parameters(equivalent_body(x, self.base))


def initial_fit(segments, radius, plate):
    blocks, rhs = [], []
    for s in segments:
        v = savgol_filter(s['v'], 11, 3)
        a = savgol_filter(s['v'], 11, 3, deriv=1, delta=.02)
        use = (abs(v) > .08) & (s['t'] > .3) & (s['t'] < s['t'][-1]-.3)
        if use.sum() < 20:
            continue
        weight = np.sqrt(s['trial_weight']/use.sum())
        grav = 9.81*np.sin(s['q'])
        current = np.interp(s['t'], s['current_t'], s['current'])
        design = np.column_stack([a, grav, np.sign(v), v, -current])
        mass = s['payload_kg']
        load = mass*((radius**2 + plate[mass])*a + radius*grav)
        blocks.append(weight*design[use])
        rhs.append(-weight*load[use])
    design, target = np.vstack(blocks), np.concatenate(rhs)
    result = lsq_linear(design, target, bounds=([.0001,.0001,0,0,.02],[50,30,200,200,100]))
    if not result.success or np.linalg.matrix_rank(design) != 5:
        raise ValueError('Initial fit failed or design lacks rank')
    return np.r_[result.x, 0.]


def momentum_candidate(segments, radius, plate):
    """An alternative training-only start when derivative noise causes open-loop drift."""
    blocks=[]
    for s in segments:
        q,t=s['q'],s['t']
        v=savgol_filter(q,11,3,deriv=1,delta=.02)
        cur=np.interp(t,s['current_t'],s['current'])
        mass=s['payload_kg']
        windows=[]
        for start in range(6,len(q)-17,10):
            end=start+10
            sl=slice(start,end+1)
            if np.min(np.abs(v[sl])) < .08 or np.min(v[sl])*np.max(v[sl]) <= 0:
                continue
            dt=t[end]-t[start]
            averages=np.trapezoid(np.stack([9.81*np.sin(q[sl]),9.81*np.cos(q[sl]),cur[sl]]),t[sl],axis=1)/dt
            windows.append([(v[end]-v[start])/dt,*averages,np.sign(v[start]),(q[end]-q[start])/dt,mass])
        if windows:
            w=np.sqrt(s['trial_weight']/len(windows))
            blocks.extend([row+[w] for row in windows])
    a,gs,gc,amps,sg,v,m,w=np.asarray(blocks).T
    ji=np.array([plate[k] for k in m])+radius**2
    def solve(delta):
        g=gs*np.cos(delta)+gc*np.sin(delta)
        design=w[:,None]*np.column_stack([a,g,sg,v,-amps])
        target=-w*m*(ji*a+radius*g)
        return lsq_linear(design,target,bounds=([.0001,.0001,0,0,.02],[50,30,200,200,100]))
    delta=minimize_scalar(lambda d:solve(d).cost,bounds=(-.25,.25),method='bounded').x
    return np.r_[solve(delta).x,delta]


def optimize(training, base, plate, seed):
    scale = np.r_[np.maximum(seed[:5], [.02,.02,.05,.03,.1]), .10]
    lo = np.array([max(.0001,seed[0]*.15), max(.0001,seed[1]*.15),0,0,max(.02,seed[4]*.2),-.25])/scale
    hi = np.r_[scale[:5]*5,.25]/scale
    rng = np.random.default_rng(20261210)
    stages = []
    momentum = momentum_candidate(training,base.payload_radius_m,plate)
    best = seed/scale
    for dt in [.004, .001]:
        runner = MomentReplay(training, base, plate, dt)
        best_loss = float('inf')
        evaluations = 0

        def residual(z):
            nonlocal best, best_loss, evaluations
            r = runner.residual(z*scale)
            loss = float(r@r)
            evaluations += 1
            if loss < best_loss:
                best, best_loss = z.copy(), loss
            return r

        def objective(z):
            r = residual(z)
            return float(r@r)

        def local(n):
            least_squares(residual, best, bounds=(lo,hi), diff_step=.0015, max_nfev=n,
                          x_scale='jac', ftol=1e-6, xtol=2e-5, gtol=1e-7)

        try:
            residual(best)
            residual(seed/scale)
            residual(np.clip(momentum/scale,lo,hi))
            local(18 if dt == .004 else 12)
            if dt == .004:
                pop = rng.uniform(lo,hi,(12,6))
                pop[0] = best
                pop[1:8] = np.clip(best+rng.normal(0,.17,(7,6)),lo,hi)
                differential_evolution(objective, list(zip(lo,hi)), init=pop, maxiter=4,
                                       polish=False, rng=rng)
                local(12)
                # Directional search supplements finite differences around sticking.
                minimize(objective,best,method='Powell',
                         bounds=list(zip(np.maximum(lo,best-.25),np.minimum(hi,best+.25))),
                         options={'maxfev':70,'xtol':.001,'ftol':1e-5})
        finally:
            runner.close()
        stages.append(dict(dt_s=dt, evaluations=evaluations, train_rmse_deg=float(np.degrees(np.sqrt(best_loss)))))
    return best*scale, dict(stages=stages, momentum_start=momentum.tolist(),
                            lower=(lo*scale).tolist(), upper=(hi*scale).tolist())


def aggregate(rows):
    return dict(trials=len({(r['payload_kg'],r['trial_id']) for r in rows}), segments=len(rows),
                **aggregate_errors(rows))


def check_xml(p, mass, x):
    xml = model_xml(p, mass)
    model = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(model)
    for q in (-.8, 0., .6):
        d.qpos[0] = q
        mujoco.mj_forward(model,d)
        expected_j = x[0] + mass*(p.payload_radius_m**2 + p.payload_centroid_inertia_per_kg_m2)
        expected_g = (x[1]+mass*p.payload_radius_m)*9.81*np.sin(q+x[5])
        np.testing.assert_allclose([d.M[0], d.qfrc_bias[0]], [expected_j,expected_g], rtol=1e-9,atol=1e-9)
    return xml


def fit_one(model_dir, out, plate_config):
    conditions = json.loads((model_dir/'conditions.json').read_text())
    radius = conditions['fixture']['payload_center_radius_m']
    loads = sorted(conditions['payloads_kg'])
    plate = {m:float(plate_config.get(f'{m:g}',0.)) for m in loads}
    base = Parameters(payload_radius_m=radius, current_to_torque_Nm_A=1.)
    segments = load_segments(model_dir/'index.json')
    if len(loads)!=3 or len(segments)!=60 or any(np.any(s['current']) for s in segments if s['phase']=='release'):
        raise ValueError('Unexpected dataset size or passive current')
    raw = dict(model=model_dir.name, index_sha256=sha(model_dir/'index.json'),
               conditions_sha256=sha(model_dir/'conditions.json'), radius_m=radius,
               plate_centroid_inertia_per_kg_m2=plate, loads_kg=loads,
               versions=dict(mujoco=mujoco.__version__,numpy=np.__version__,scipy=scipy.__version__), splits={})
    rows = []
    for split in ('repeat','high_load'):
        training = [s for s in segments if s['role']=='fit' and (split=='repeat' or s['payload_kg']<loads[-1])]
        held = [s for s in segments if (s['role']=='validation' if split=='repeat' else s['payload_kg']==loads[-1])]
        assert not ({s['key'] for s in training} & {s['key'] for s in held})
        assert (len(training),len(held)) == ((30,30) if split=='repeat' else (20,20))
        print(model_dir.name,split,'optimizing',flush=True)
        seed = initial_fit(training,radius,plate)
        final, log = optimize(training,base,plate,seed)
        run = dict(linear=dict(zip(KEYS,seed)), refined=dict(zip(KEYS,final)), optimization=log, scores={})
        raw['splits'][split] = run
        evaluation = training + held
        replay = MomentReplay(evaluation,base,plate,.001)
        try:
            for stage,x in [('linear',seed),('refined',final)]:
                prediction = replay.run(x)
                detail = metrics(evaluation,prediction)
                train_keys = {s['key'] for s in training}
                for r in detail:
                    r.update(split=split,stage=stage,partition='train' if r['key'] in train_keys else 'held')
                rows.extend(detail)
                run['scores'][stage] = {part:aggregate([r for r in detail if r['partition']==part]) for part in ('train','held')}
        finally:
            replay.close()
        fine = MomentReplay(evaluation,base,plate,.0005)
        try:
            half = fine.run(final)
            run['half_step_worst_segment_rmse_deg'] = max(float(np.sqrt(np.mean(np.degrees(half[k][0]-q)**2)))
                                                         for k,(q,v) in prediction.items())
        finally:
            fine.close()
        for mass in loads:
            p = replace(equivalent_body(final,base),payload_centroid_inertia_per_kg_m2=plate[mass])
            xml = check_xml(p,mass,final)
            if split=='repeat':
                (out/f'payload_{mass:g}kg.xml').write_text(xml)
        print(model_dir.name,split,run['scores'],flush=True)
    save_csv(out/'segments.csv',rows)
    save_json(out/'result.json',raw)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model_dir',type=Path)
    parser.add_argument('output_root',type=Path)
    parser.add_argument('--plates-json',type=Path,help='Map of payload kg to centroidal inertia per kg in m²')
    args=parser.parse_args()
    plate = json.loads(args.plates_json.read_text()) if args.plates_json else DEFAULT_PLATES
    args.output_root.mkdir(parents=True,exist_ok=True)
    destination = args.output_root / args.model_dir.name
    if destination.exists():
        raise FileExistsError(destination)
    with TemporaryDirectory(dir=args.output_root) as tmp:
        folder=Path(tmp)/args.model_dir.name
        folder.mkdir()
        fit_one(args.model_dir,folder,plate)
        folder.rename(destination)


if __name__=='__main__':
    main()
