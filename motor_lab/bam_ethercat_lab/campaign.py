"""Shared commissioning, trial execution and logging for bench and offline runs."""
import csv
import hashlib
import json
import math
from datetime import datetime, timezone
from pathlib import Path

from .plan import (DISABLE_TIMEOUT_S, PROTOCOL, current_bench,
                   RELEASE_SECONDS, RETURN_SPEED, alignment_travel_rad,
                   drive_disabled, duration, quintic, target, torque_off)

FIELDS = ("trial_id", "trajectory", "repeat", "sign", "role", "phase", "t_s", "controlword",
          "mode_command", "target_counts", "q_command_rad", "velocity_command_rad_s", "tx_ns", "rx_ns",
          "dc_ns", "wkc", "statusword", "mode", "position_raw", "motor_velocity_raw", "torque_permille",
          "current_permille", "current_A", "q_relative_rad", "velocity_rad_s", "tracking_error_rad")


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def save(path, obj):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False)+"\n")
    tmp.replace(path)


class Synthetic:
    """Idealized encoder and quantized current solely for exercising the acquisition path."""

    def __init__(self, zero, payload):
        self.zero = self.count = zero
        bench = current_bench()
        profile = bench.profile
        self.scale = profile.get("current_scale_mA", 62943)
        self.rad_per_count = bench.rad_per_count
        self.cycle_ns = bench.cycle_ns
        # These stand-ins drive synthetic current only. Hardware fixture fields stay unknown.
        if profile["arm_kg"] is None:
            arm_moment = profile.get("synthetic_arm_first_moment_kg_m", 0.5)
            radius = profile.get("payload_radius_m")
            self.moment = arm_moment + payload * (profile["arm_length_m"] if radius is None else radius)
            self.gain = profile.get("motor_Kt_Nm_A", 0.065) * profile["device"]["gear_ratio"]
        else:
            self.moment = profile["arm_kg"] * profile["arm_com_estimate_m"] + payload * profile["payload_radius_m"]
            self.gain = 5.304
        self.ns = 10**9
        self.enabled = False
        self.enabled_count = zero
        self.passive_stop = zero

    def cycle(self, word, counts, mode=8):
        old = self.count
        if word in (15, 31):
            self.count = counts
            self.enabled_count = counts
        elif word == 0 and ((self.enabled and self.enabled_count != self.zero) or self.passive_stop != self.zero):
            if self.enabled:
                # Nonzero stopping angle exercises reacquisition; not a plant prediction.
                self.passive_stop = self.zero + round(.3 * (old-self.zero))
            self.count += round((self.passive_stop-self.count)*self.cycle_ns/1e9)
        if word != 0:
            self.passive_stop = self.zero
        self.enabled = word in (15, 31)
        q = (self.count-self.zero)*self.rad_per_count
        v = (self.count-old)*self.rad_per_count*1e9/self.cycle_ns
        amps = (self.moment*9.81*math.sin(q) / self.gain
                + .25*math.tanh(v/.003)) if word in (15, 31) else 0.
        raw = round(amps*1e6/self.scale)
        self.ns += self.cycle_ns
        return dict(tx_ns=self.ns, rx_ns=self.ns+80000, dc_ns=self.ns, wkc=3,
                    statusword={0:0x40, 6:0x21, 7:0x23, 15:0x27, 31:0x27}[word],
                    mode=mode, position_raw=self.count, motor_velocity_raw=round(v*65536*51/math.tau),
                    torque_permille=0, current_permille=raw, current_A=raw*self.scale/1e6)


def acquire(bus, stage, trial, zero, writer, start_window, release):
    bench = current_bench()
    profile = bench.profile
    limits = profile[stage]
    feedback_current_limit = limits.get("feedback_current_limit_a", limits["current_a"])
    align_travel = alignment_travel_rad(stage)
    previous = None
    current_min = math.inf
    current_max = -math.inf
    extrema = [0., 0.]
    jog_peaks = [0., 0.]
    max_tracking = 0.
    base = {k:trial[k] for k in ("trial_id", "repeat", "sign", "role")}
    base["trajectory"] = trial["name"]

    def sample(word, q_cmd, v_cmd, phase, t=0., mode=8):
        nonlocal previous, current_min, current_max, max_tracking
        passive = q_cmd is None
        raw_target = previous[1] if passive else zero + round(q_cmd/bench.rad_per_count)
        travel = align_travel if phase in ("stationary", "enable", "align") else limits["travel_rad"]
        if not passive and (abs(q_cmd) >= travel or abs(v_cmd) > limits["drive_speed_rad_s"]):
            raise RuntimeError("Command outside planned envelope")
        fb = bus.cycle(word, raw_target, mode)
        if phase == "release_transition":
            release.setdefault("disable_command_tx_ns", fb["tx_ns"])
            if drive_disabled(fb["statusword"]):
                release.setdefault("disabled_status_rx_ns", fb["rx_ns"])
            if abs(fb["current_permille"]) <= 1:
                release.setdefault("low_current_rx_ns", fb["rx_ns"])
            if torque_off(fb["statusword"], fb["current_permille"]):
                phase = "release"
                release["start_rx_ns"] = fb["rx_ns"]
        if phase == "release":
            t = (fb["rx_ns"]-release["start_rx_ns"])/1e9
        elif phase == "release_transition":
            t = (fb["rx_ns"]-release["disable_command_tx_ns"])/1e9
        stamp = (fb["tx_ns"] + fb["rx_ns"])//2
        pos = fb["position_raw"]
        dt = (stamp-previous[0])/1e9 if previous else 0.
        if previous and (dt <= 0 or dt*1000 > profile["max_cycle_gap_ms"] or fb["dc_ns"] <= previous[2]):
            raise RuntimeError("Invalid sample clock")
        v = (pos-previous[1])*bench.rad_per_count/dt if previous else 0.
        q = (pos-zero)*bench.rad_per_count
        error = None if passive else q_cmd-q
        amps = fb["current_A"]
        writer.writerow(dict(base, **fb, phase=phase, t_s=t, controlword=word, mode_command=mode,
                             target_counts=raw_target, q_command_rad=q_cmd, velocity_command_rad_s=v_cmd,
                             q_relative_rad=q, velocity_rad_s=v, tracking_error_rad=error))
        previous = stamp, pos, fb["dc_ns"]
        if fb["statusword"] & 0x888:
            raise RuntimeError(f"Drive fault, warning or internal limit: {fb['statusword']:#x}")
        if phase == "stationary" and abs(q) > start_window:
            raise RuntimeError(f"Disabled encoder differs from downward reference: PDO={pos}, reference={zero}, "
                               f"offset={math.degrees(q):+.3f} deg. Check physical alignment and reference.")
        if phase in ("release", "release_settle") and not drive_disabled(fb["statusword"]):
            raise RuntimeError("Drive left disabled state during passive observation")
        if phase == "release":
            release["peak_abs_current_A"] = max(release.get("peak_abs_current_A", 0.), abs(amps))
            if abs(fb["current_permille"]) > 1:
                release["samples_above_zero_band"] += 1
        if (abs(q) > travel or abs(v) > (release["speed_limit_rad_s"] if passive else limits["speed_limit_rad_s"])
                or (word != 0 and abs(error) >= limits["tracking_rad"])
                or not math.isfinite(amps) or abs(amps) > feedback_current_limit):
            raise RuntimeError(f"Feedback exceeded limits: q={q:.5f}, v={v:.4f}, err={error}, I={amps:.3f}")
        if phase not in ("enable", "reacquire") and word == 31 and (fb["statusword"] & 0x6f != 0x27 or fb["mode"] != 8):
            raise RuntimeError("CSP mode or operation enabled feedback lost")
        if phase in ("body", "jog", "range_sweep"):
            current_min, current_max = min(current_min, amps), max(current_max, amps)
            extrema[:] = min(extrema[0], q), max(extrema[1], q)
            max_tracking = max(max_tracking, abs(error))
            if phase == "jog":
                if q_cmd > 0:
                    jog_peaks[1] = max(jog_peaks[1], q)
                elif q_cmd < 0:
                    jog_peaks[0] = min(jog_peaks[0], q)
        return fb, q, v

    # Observe the disabled encoder at rest before latching the first CSP target.
    initial = None
    q = 0.
    for _ in range(math.ceil(.5e9/bench.cycle_ns)):
        fb, q, v = sample(0, q, 0., "stationary", mode=0)
        if initial is None:
            initial = q
        if (fb["statusword"] & 4 or abs(q-initial) > profile["stationary_drift_rad"]
                or abs(v) > profile["settle_velocity_rad_s"]):
            raise RuntimeError("Shaft not stationary at the saved downward reference")
    hold = q
    # A healthy C1 can enter CSP without issuing the optional fault reset word.
    def enable(position, phase):
        for word, mode, expected in ((6, 0, 0x21), (6, 8, 0x21), (7, 8, 0x23), (15, 8, 0x27), (31, 8, 0x27)):
            for _ in range(math.ceil(1e9/bench.cycle_ns)):
                fb, q, v = sample(word, position, 0., phase, mode=mode)
                if (abs(q-position) > profile["stationary_drift_rad"]
                        or (phase == "reacquire" and abs(v) >= profile["settle_velocity_rad_s"])):
                    raise RuntimeError("Unexpected motion during enable")
                if fb["statusword"] & 0x6f == expected and (mode == 0 or fb["mode"] == 8):
                    break
            else:
                raise RuntimeError(f"Drive did not acknowledge controlword {word:#x} / mode {mode}")

    def play(end, fn):
        origin = previous[0]
        t = 0.
        while True:
            pos, velocity, phase = fn(t)
            sample(31, pos, velocity, phase, t)
            if t >= end:
                break
            t = min(end, (previous[0]-origin)/1e9)

    def settle(phase, position=0.):
        stable = 0.
        started = previous[0]
        while (previous[0]-started)/1e9 < profile["settle_timeout_s"]:
            last = previous[0]
            if position is None:
                _, q, v = sample(0, None, None, phase, mode=0)
            else:
                _, q, v = sample(31, position, 0., phase)
            if (position is None or abs(q-position) < profile["settle_error_rad"]) and abs(v) < profile["settle_velocity_rad_s"]:
                stable += (previous[0]-last)/1e9
                if stable >= profile["settle_time_s"]:
                    return q
            else:
                stable = 0.
        raise RuntimeError(f"Timed out waiting for {phase} to settle")

    enable(hold, "enable")
    align_s = max(1., 1.875*abs(hold)/(.8*profile["jog"]["drive_speed_rad_s"]))
    play(align_s, lambda t: (*quintic(t, align_s, hold, 0.), "align"))
    settle("align")
    play(duration(trial), lambda t: target(trial, t))
    if current_max-current_min < bus.scale/1e6:
        raise RuntimeError("Current PDO flat during excitation; inspect before accepting trial")
    if trial["name"] == "lift_and_drop":
        top = target(trial, duration(trial))[0]
        release["settled_top_rad"] = settle("top_hold", top)
        release["samples_above_zero_band"] = 0
        while "start_rx_ns" not in release:
            fb, q, v = sample(0, None, None, "release_transition", mode=0)
            if (fb["rx_ns"]-release["disable_command_tx_ns"])/1e9 >= DISABLE_TIMEOUT_S:
                raise RuntimeError("Drive did not confirm torque withdrawal in time")
        release.update(start_q_rad=q, start_v_rad_s=v)
        while fb["rx_ns"]-release["start_rx_ns"] < RELEASE_SECONDS*1e9:
            fb, q, v = sample(0, None, None, "release", mode=0)
        release.update(end_rx_ns=fb["rx_ns"], end_q_rad=q, end_v_rad_s=v)
        stopped = settle("release_settle", None)
        release["reacquire_q_rad"] = stopped
        enable(stopped, "reacquire")
        return_s = max(2., 1.875*abs(stopped)/RETURN_SPEED)
        play(return_s, lambda t: (*quintic(t, return_s, stopped, 0.), "return_from_release"))
    settle("settle")
    if stage == "jog":
        required_deg = trial.get("min_excursion_fraction", .8) * limits["amplitude_deg"]
        if min(-jog_peaks[0], jog_peaks[1]) < math.radians(required_deg):
            raise RuntimeError(f"Jog failed to reach both signed encoder excursions of {required_deg:.2f} deg: "
                               f"positive {math.degrees(jog_peaks[1]):+.3f}, negative {math.degrees(jog_peaks[0]):+.3f}")
    return dict(initial_offset_rad=hold, position_range_rad=extrema, current_range_A=[current_min,current_max],
                max_tracking_error_rad=max_tracking)


def record(root, source, stage, trial, payload, reference, bus_factory):
    bench = current_bench()
    profile = bench.profile
    if payload not in profile["payloads_kg"]:
        raise ValueError("Payload outside selected model schedule")
    now = datetime.now(timezone.utc)
    run = Path(root) / source / (now.strftime("%Y%m%dT%H%M%S_%fZ")
                                 + f"_{stage}_p{payload}_t{trial['trial_id']:02}")
    run.mkdir(parents=True, exist_ok=False)
    meta = dict(status="in_progress", source=source, started_utc=now.isoformat(),
                stage=stage, trial=trial, payload_kg=payload, profile=profile, profile_hash=bench.profile_hash,
                reference=reference, reference_hash=digest(reference), protocol=PROTOCOL,
                passive_release="drive_disable" if trial["name"] == "lift_and_drop" else "not_scheduled")
    release = {}
    if trial["name"] == "lift_and_drop":
        release["speed_limit_rad_s"] = bench.release_speed_limit_rad_s
        meta["release"] = release
    # A legacy, single-SDO reference can be stale after power-up.
    verified = (len(reference.get("stationary_sdo", [])) == 3 or "stationary_pdo" in reference
                or reference.get("source") == "synthetic")
    meta["alignment_window_rad"] = profile["start_tolerance_rad"] if verified else profile["stationary_drift_rad"]
    save(run/"manifest.json", meta)
    try:
        with (run/"samples.csv").open("x", newline="", buffering=65536) as f:
            writer = csv.DictWriter(f, fieldnames=FIELDS)
            writer.writeheader()
            with bus_factory(meta) as bus:
                # Preserve the original configuration before the first enable, even on power loss.
                save(run/"manifest.json", meta)
                meta["quality"] = acquire(bus, stage, trial, reference["down_counts"], writer,
                                          meta["alignment_window_rad"], release)
        meta["status"] = "complete"
    except BaseException as err:
        meta.update(status="aborted", reason=f"{type(err).__name__}: {err}")
        if err.__context__ is not None:
            meta["preceding_error"] = str(err.__context__)
        raise
    finally:
        meta["ended_utc"] = datetime.now(timezone.utc).isoformat()
        save(run/"manifest.json", meta)
    return run
