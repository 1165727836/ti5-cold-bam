"""Official BAM body formulas with explicit amplitude/time scaling and logged bridges."""
import math
from dataclasses import dataclass, asdict


@dataclass
class Settings:
    preset: str = 'full'
    amplitude_scale: float = 1.0
    trajectory_speed_rad_s: float = 1.2
    repeats: int = 2
    command_hz: float = 50.0
    sample_hz: float = 100.0
    drive_speed_rad_s: float = 1.24
    active_speed_limit_rad_s: float = 1.5
    release_speed_limit_rad_s: float = 2.5
    current_limit_a: float = 15.0
    travel_limit_rad: float = 2.2
    error_limit_rad: float = .7
    temperature_limit_c: float = 60.0
    feedback_timeout_s: float = .2
    release_s: float = 15.0
    rest_s: float = 3.0
    settle_timeout_s: float = 8.0
    settle_error_rad: float = .04
    settle_speed_rad_s: float = .015
    arm_mass_kg: float = 6.3
    com_radius_m: float = .25
    payload_mass_kg: float = 0.0
    payload_radius_m: float = 0.0

    def validate(self):
        for key,value in asdict(self).items():
            if key != 'preset' and (isinstance(value,bool) or not math.isfinite(value) or value < 0):
                raise ValueError(f'{key} must be finite and nonnegative')
        if self.preset not in ('rehearsal','full'):
            raise ValueError('preset must be rehearsal or full')
        if not 0 < self.amplitude_scale <= 2 or not .1 < self.travel_limit_rad <= math.pi:
            raise ValueError('amplitude_scale must be in (0,2]; travel must be in (0.1,pi] rad')
        if not .05 <= self.trajectory_speed_rad_s < .98*self.drive_speed_rad_s:
            raise ValueError('trajectory speed budget must be below 98% of drive speed limit')
        if not 1 <= self.repeats <= 5 or int(self.repeats) != self.repeats:
            raise ValueError('repeats must be integer 1..5')
        if not 10 <= self.command_hz <= 100 or not self.command_hz <= self.sample_hz <= 200:
            raise ValueError('invalid command/sample rate')
        if not .05 <= self.drive_speed_rad_s < self.active_speed_limit_rad_s <= 1.5:
            raise ValueError('drive speed must be below active software speed limit')
        if not self.active_speed_limit_rad_s <= self.release_speed_limit_rad_s <= 3:
            raise ValueError('release speed limit must be >= active limit, <=3 rad/s')
        if not 0 < self.current_limit_a <= 20 or not 0 < self.error_limit_rad <= self.travel_limit_rad:
            raise ValueError('invalid current/error threshold')
        if not 0 < self.temperature_limit_c <= 80 or not .1 <= self.feedback_timeout_s <= .5:
            raise ValueError('invalid temperature/feedback timeout')
        if not 1 <= self.release_s <= 60 or not 0 <= self.rest_s <= 120:
            raise ValueError('invalid release/rest duration')
        if not 1 <= self.settle_timeout_s <= 30 or not 0 < self.settle_error_rad <= .1 or not 0 < self.settle_speed_rad_s <= .05:
            raise ValueError('invalid settle criteria')
        if self.arm_mass_kg <= 0 or self.com_radius_m <= 0 or (self.payload_mass_kg and self.payload_radius_m <= 0):
            raise ValueError('invalid fixture metadata')
        return self


# Peak derivatives of official q(u), u in [0,6], with conservative rounding.
# up/down and lift peaks follow analytically from cubic smoothstep.
OFFICIAL_PEAK_SPEED = {'up_and_down': math.pi/4, 'lift_and_drop': 3*math.pi/8,
                       'sin_sin': 3.674393, 'sin_time_square': 11.758360}
OFFICIAL_BODY_DURATION = {'up_and_down':6., 'lift_and_drop':2., 'sin_sin':6., 'sin_time_square':6.}


def trials(cfg):
    if cfg.preset == 'rehearsal':
        return [dict(name='rehearsal', sign=1, repeat=1, amplitude=.05, amplitude_scale=1.,time_scale=1.)]
    result=[]
    for repeat in range(1,cfg.repeats+1):
        for name in ('up_and_down','sin_sin','sin_time_square','lift_and_drop'):
            scale=max(1,math.ceil(OFFICIAL_PEAK_SPEED[name]*cfg.amplitude_scale/cfg.trajectory_speed_rad_s))
            for sign in ((1,-1) if repeat%2 else (-1,1)):
                amplitude=(math.pi/2 if name in ('up_and_down','lift_and_drop') else 1.)*cfg.amplitude_scale
                result.append(dict(name=name,sign=sign,repeat=repeat,amplitude=amplitude,
                                   amplitude_scale=cfg.amplitude_scale,time_scale=float(scale)))
    return result


def quintic(t, duration, start, end, v0=0., v1=0.):
    """Quintic Hermite position, velocity; zero endpoint acceleration."""
    u=max(0.,min(1.,t/duration)); delta=end-start; a=v0*duration; b=v1*duration
    c3=10*delta-6*a-4*b; c4=-15*delta+8*a+7*b; c5=6*delta-3*a-3*b
    return (start+a*u+c3*u**3+c4*u**4+c5*u**5,
            (a+3*c3*u*u+4*c4*u**3+5*c5*u**4)/duration)


def cubic(t,duration,start,end):
    """Official BAM zero-endpoint-velocity cubic; acceleration can jump at knots."""
    u=max(0.,min(1.,t/duration));delta=end-start
    return start+delta*u*u*(3-2*u),delta*6*u*(1-u)/duration


def body(trial,t):
    name=trial['name'];sign=trial['sign']
    if name=='rehearsal':
        A=trial['amplitude']*sign
        nodes=(0,A,0,-A,0);leg=min(3,int(max(0,t)/2.5))
        return quintic(t-leg*2.5,2.5,nodes[leg],nodes[leg+1])
    scale=trial['amplitude_scale']*sign;T=trial['time_scale'];u=t/T
    if name=='lift_and_drop':return cubic(t,2*T,0,scale*math.pi/2)
    if name=='up_and_down':
        if u<=3:return cubic(t,3*T,0,scale*math.pi/2)
        return cubic(t-3*T,3*T,scale*math.pi/2,scale*.8*math.pi/2)
    if name=='sin_sin':
        f=math.pi/2*math.sin(u)+.5*math.sin(5*u)*math.sin(2*u)
        df=math.pi/2*math.cos(u)+2.5*math.cos(5*u)*math.sin(2*u)+math.sin(5*u)*math.cos(2*u)
        return scale*f,scale*df/T
    return scale*math.sin(u*u),scale*2*u/T*math.cos(u*u)


def body_duration(trial):
    return 10. if trial['name']=='rehearsal' else OFFICIAL_BODY_DURATION[trial['name']]*trial['time_scale']


def excitation(trial,t):
    """C1 connections to official bodies; bridges use quintic polynomials.

    Cubic body acceleration jumps are preserved, as in BAM.
    """
    n=body_duration(trial); start,v0=body(trial,0); end,v1=body(trial,n)
    if t<3:return (*quintic(t,3,0,start,0,v0),'entry')
    if t<3+n:return (*body(trial,t-3),'body')
    if trial['name']=='lift_and_drop':return end,0.,'release_hold'
    return (*quintic(t-3-n,6,end,0,v1,0),'exit')


def excitation_duration(trial):
    return 3+body_duration(trial)+(0 if trial['name']=='lift_and_drop' else 6)


def preview_rows(cfg):
    rows=[]
    for index,trial in enumerate(trials(cfg),1):
        count=math.ceil(excitation_duration(trial)*cfg.command_hz)
        for k in range(count+1):
            t=min(k/cfg.command_hz,excitation_duration(trial));q,v,phase=excitation(trial,t)
            rows.append(dict(trial=index,name=trial['name'],sign=trial['sign'],repeat=trial['repeat'],t_s=t,q_relative_rad=q,velocity_rad_s=v,phase=phase))
    return rows


def validate_trajectory(cfg):
    cfg.validate()
    peak_q=peak_v=peak_a=0.;checks=[]
    # Check unique shapes on a grid finer than outgoing commands, including bridges.
    for trial in trials(cfg):
        if any(c['name']==trial['name'] for c in checks):continue
        dt=.001;count=math.ceil(excitation_duration(trial)/dt);last_v=None
        local_q=local_v=local_a=0.;body_peak_v=0.
        for k in range(count+1):
            t=min(k*dt,excitation_duration(trial));q,v,_=excitation(trial,t)
            local_q=max(local_q,abs(q));local_v=max(local_v,abs(v))
            if 3<=t<=3+body_duration(trial):body_peak_v=max(body_peak_v,abs(v))
            if last_v is not None:local_a=max(local_a,abs(v-last_v)/dt)
            last_v=v
        peak_q=max(peak_q,local_q);peak_v=max(peak_v,local_v);peak_a=max(peak_a,local_a)
        checks.append(dict(name=trial['name'],time_scale=trial['time_scale'],body_duration_s=body_duration(trial),
                           official_peak_velocity_rad_s=OFFICIAL_PEAK_SPEED.get(trial['name']),
                           peak_position_rad=local_q,peak_velocity_rad_s=local_v,body_peak_velocity_rad_s=body_peak_v,
                           sampled_peak_acceleration_rad_s2=local_a))
        if trial['name']!='rehearsal' and body_peak_v>cfg.trajectory_speed_rad_s+1e-6:
            raise ValueError('body exceeds trajectory speed budget')
    if peak_q >= cfg.travel_limit_rad or peak_v >= cfg.drive_speed_rad_s*.98:
        raise ValueError('trajectory/bridges exceed travel or drive speed; lower amplitude scale or adjust explicit limits')
    return dict(settings=asdict(cfg),trials=trials(cfg),count=len(trials(cfg)),
                trajectory_definition='bam_official_bodies_v2',
                official_source='https://github.com/Rhoban/bam/blob/main/bam/trajectory.py',
                peak_command_position_rad=peak_q,peak_command_velocity_rad_s=peak_v,
                sampled_peak_acceleration_rad_s2=peak_a,trajectory_checks=checks,
                excitation_total_s=sum(excitation_duration(t) for t in trials(cfg)),
                note='Official body formulas, integer time stretch to speed budget, separate entry/exit/return/settle and brake release. COM is an estimate. No gain changes.')
