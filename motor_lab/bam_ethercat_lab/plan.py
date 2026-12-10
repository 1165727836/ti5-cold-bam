"""Output-side radians, relative to the newly measured downward reference."""
from contextlib import contextmanager
from contextvars import ContextVar
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path

from motor_lab.bam_position_lab.plan import OFFICIAL_PEAK_SPEED, Settings, excitation, excitation_duration, quintic, trials


@dataclass(frozen=True)
class Bench:
    profile: dict
    profile_hash: str
    data: Path
    rad_per_count: float
    cycle_ns: int
    release_speed_limit_rad_s: float
    loaded_release_angle_deg: float
    jog_min_excursion_fraction: float

    @classmethod
    def load(cls, model, release_speed_limit_rad_s, loaded_release_angle_deg, jog_min_excursion_fraction=.8):
        raw = Path(__file__).with_name(model + ".json").read_bytes()
        profile = json.loads(raw)
        data = Path(__file__).resolve().parents[1] / "data/bam_ethercat" / model
        return cls(profile, hashlib.sha256(raw).hexdigest(), data,
                   math.tau / profile["output_counts_per_rev"], round(profile["cycle_ms"] * 1e6),
                   release_speed_limit_rad_s, loaded_release_angle_deg, jog_min_excursion_fraction)


# The passive observation threshold is recorded per release in the trial manifest.
BENCHES = {
    "ri40_52_51": Bench.load("ri40_52_51", release_speed_limit_rad_s=6.0, loaded_release_angle_deg=50,
                             jog_min_excursion_fraction=.5),
    "ri50_60_51": Bench.load("ri50_60_51", release_speed_limit_rad_s=6.0, loaded_release_angle_deg=50,
                             jog_min_excursion_fraction=.5),
    "ri60_70_51": Bench.load("ri60_70_51", release_speed_limit_rad_s=6.0, loaded_release_angle_deg=50,
                             jog_min_excursion_fraction=.5),
    "ri100_120_51": Bench.load("ri100_120_51", release_speed_limit_rad_s=3.5, loaded_release_angle_deg=90),
    "ri70_80_51": Bench.load("ri70_80_51", release_speed_limit_rad_s=6.0, loaded_release_angle_deg=50),
    "ri80_97_51": Bench.load("ri80_97_51", release_speed_limit_rad_s=6.0, loaded_release_angle_deg=50,
                             jog_min_excursion_fraction=.5),
}
DEFAULT_MODEL = "ri100_120_51"
_default = BENCHES[DEFAULT_MODEL]
_selected = ContextVar("ec_bam_bench", default=_default)
current_bench = _selected.get


@contextmanager
def use_model(model):
    token = _selected.set(BENCHES[model])
    try:
        yield
    finally:
        _selected.reset(token)


# Public defaults retained for the archived RI100 analysis and brake tool.
PROFILE_PATH = Path(__file__).with_name(DEFAULT_MODEL + ".json")
PROFILE, PROFILE_HASH, DATA = _default.profile, _default.profile_hash, _default.data
RAD_PER_COUNT, CYCLE_NS = _default.rad_per_count, _default.cycle_ns
PROFILES = {b.profile_hash: b.profile for b in BENCHES.values()}
for archived_name in ("ri100_120_51_v2.json", "ri80_97_51_v1.json", "ri80_97_51_v2.json",
                      "ri60_70_51_v1.json", "ri40_52_51_v1.json", "ri40_52_51_v2.json"):
    archived_bytes = PROFILE_PATH.with_name(archived_name).read_bytes()
    PROFILES[hashlib.sha256(archived_bytes).hexdigest()] = json.loads(archived_bytes)
# RI80 changed its current limit, RI60 its third load, and RI40 its unloaded release
# angle and then its current feedback threshold. Review uses each trial's recorded profile.
COMPATIBLE_PROFILE_GROUPS = tuple(
    frozenset(h for h, p in PROFILES.items() if p["profile"] in versions)
    for versions in (("ri80-97-51-cold-active-v2", "ri80-97-51-cold-active-v3"),
                     ("ri60-70-51-cold-active-v1", "ri60-70-51-cold-active-v2"),
                     ("ri40-52-51-cold-active-v1", "ri40-52-51-cold-active-v2", "ri40-52-51-cold-active-v3"))
)
PROTOCOL = "csp_disable_release_v1"
RELEASE_SECONDS = 15.
RETURN_SPEED = .25
DISABLE_TIMEOUT_S = 1.


def compatible_profile_hashes(hashes):
    if len(hashes) <= 1:
        return bool(hashes)
    return any(hashes <= group for group in COMPATIBLE_PROFILE_GROUPS)


def drive_disabled(statusword):
    # C1 1.9.3.1 reports 0x1231 (ready to switch on) with word 0.
    return statusword & 0x4f == 0x40 or statusword & 0x6f == 0x21


def torque_off(statusword, current_permille):
    # Measurable proxy for loss of holding torque: drive disabled and current
    # indistinguishable from zero to within one signed current PDO count.
    return drive_disabled(statusword) and abs(current_permille) <= 1


def alignment_travel_rad(stage):
    # Starting pose and excursion about the saved reference are separate limits.
    profile = current_bench().profile
    return max(profile[stage]["travel_rad"], profile["start_tolerance_rad"] + profile["stationary_drift_rad"])


def schedule(stage, speed_budget=None, *, payload_kg=0, profile=None):
    bench = current_bench()
    if stage == "jog":
        return [dict(trial_id=0, name="jog", repeat=0, sign=1, role="commissioning",
                     min_excursion_fraction=bench.jog_min_excursion_fraction)]
    if profile is None:
        profile = bench.profile
    speeds = profile["probe"]["speeds_rad_s"]
    if stage == "probe":
        return [dict(trial_id=i, name="range_sweep", repeat=1, sign=1, role="commissioning",
                     speed_rad_s=v, amplitude=math.radians(profile["probe"]["amplitude_deg"]))
                for i, v in enumerate(speeds, 1)]
    a = profile["active"]
    budget = a.get("formal_speed_budget_rad_s", a["trajectory_speed_rad_s"]) if speed_budget is None else speed_budget
    if budget not in speeds:
        raise ValueError("Choose a speed budget from the range-test tiers")
    cfg = Settings(amplitude_scale=a["amplitude_scale"], trajectory_speed_rad_s=budget)
    batch = trials(cfg)
    if budget > a["trajectory_speed_rad_s"]:
        # Retain the original 101:1 timings at the comparison speed. Above it,
        # continuous time scaling lets the chirp actually reach the measured tier.
        for trial in batch:
            trial["time_scale"] = max(1., OFFICIAL_PEAK_SPEED[trial["name"]]*cfg.amplitude_scale/budget)
    # Scale excursion at the original timing for selected load/trajectory combinations.
    factors = a.get("amplitude_factors_by_payload_kg", {}).get(f"{payload_kg:g}", {})
    for trial in batch:
        if trial["name"] in factors:
            factor = factors[trial["name"]]
            trial["amplitude_scale"] *= factor
            trial["amplitude"] *= factor
    angle = bench.loaded_release_angle_deg if payload_kg > 0 else a.get("unloaded_release_angle_deg", 90)
    if angle != 90:
        for trial in batch:
            if trial["name"] == "lift_and_drop":
                trial.update(release_angle_deg=angle, amplitude=math.radians(angle), amplitude_scale=angle/90)
    return [dict(t, trial_id=i, speed_budget_rad_s=budget, role="fit" if t["repeat"] == 1 else "validation")
            for i, t in enumerate(batch, 1)]


def duration(trial):
    if trial["name"] == "range_sweep":
        # Peak of the unit quintic derivative is 1.875 at its midpoint.
        return 4 * 1.875 * trial["amplitude"] / trial["speed_rad_s"]
    if trial["name"] == "jog":
        return 4 * current_bench().profile["jog"]["leg_s"]
    return excitation_duration(trial)


def target(trial, t):
    if trial["name"] in ("jog", "range_sweep"):
        a = trial["amplitude"] if trial["name"] == "range_sweep" else math.radians(current_bench().profile["jog"]["amplitude_deg"])
        leg_s = duration(trial) / 4
        nodes = (0, a, 0, -a, 0)
        leg = min(3, int(max(t, 0) / leg_s))
        return (*quintic(t - leg*leg_s, leg_s, nodes[leg], nodes[leg+1]), trial["name"])
    end = excitation_duration(trial)
    if trial["name"] == "lift_and_drop" and t >= end:
        return excitation(trial, end)[0], 0., "top_hold"
    return excitation(trial, t)


def preview(stage, speed_budget=None, *, payload_kg=0):
    bench = current_bench()
    limits = bench.profile[stage]
    rows = []
    for trial in schedule(stage, speed_budget, payload_kg=payload_kg):
        end = duration(trial)
        # Sample every outgoing setpoint, including both endpoints.
        n = math.ceil(end * 1e9 / bench.cycle_ns)
        peak_q = peak_v = 0.
        for k in range(n+1):
            q, v, _ = target(trial, min(end, k*bench.cycle_ns/1e9))
            peak_q, peak_v = max(abs(q), peak_q), max(abs(v), peak_v)
        if peak_q + bench.profile["settle_error_rad"] >= limits["travel_rad"] or peak_v >= limits["drive_speed_rad_s"]:
            raise ValueError("Trajectory exceeds travel or drive speed envelope")
        lift = trial["name"] == "lift_and_drop"
        endpoint = trial["sign"] * trial["amplitude"] if lift else 0.
        if abs(target(trial, end)[0] - endpoint) > 1e-9:
            raise ValueError("Unexpected terminal position of commanded excitation")
        rows.append(dict(trial, duration_s=end, release_observation_s=RELEASE_SECONDS if lift else 0.,
                         peak_q_rad=peak_q, peak_v_rad_s=peak_v))
    return rows
