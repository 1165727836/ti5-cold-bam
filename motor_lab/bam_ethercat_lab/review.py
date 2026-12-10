"""Review new EC data and adapt its simultaneous PDO samples to bam_sim_lab.replay.Replay."""
import csv
import hashlib
import json
import math
from pathlib import Path

from .campaign import digest
from .plan import (DISABLE_TIMEOUT_S, current_bench, PROFILES, PROTOCOL, RELEASE_SECONDS,
                   RETURN_SPEED, compatible_profile_hashes, drive_disabled, duration, schedule, torque_off)

EXCITATION = {"entry", "body", "exit"}
PASSIVE = {"release_transition", "release", "release_settle"}


def checksum(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def check_release(rows, manifest):
    events = manifest["release"]
    top = [r for r in rows if r["phase"] == "top_hold"]
    passive = [r for r in rows if r["phase"] in PASSIVE]
    observed = [r for r in passive if r["phase"] == "release"]
    stopped = [r for r in passive if r["phase"] == "release_settle"]
    reacquire = [r for r in rows if r["phase"] == "reacquire"]
    returning = [r for r in rows if r["phase"] == "return_from_release"]
    if not observed or not stopped or not top:
        raise ValueError("Missing release or hold samples")
    cfg = manifest["profile"]

    def check_stable(block, target=None):
        # Acquisition counts the interval preceding each accepted sample too.
        valid_since = int(block[-1]["rx_ns"])
        for r in reversed(block):
            if (abs(float(r["velocity_rad_s"])) >= cfg["settle_velocity_rad_s"]
                    or (target is not None and abs(float(r["q_relative_rad"])-target) >= cfg["settle_error_rad"])):
                break
            valid_since = int(r["rx_ns"])
        if int(block[-1]["rx_ns"])-valid_since < cfg["settle_time_s"]*1e9-cfg["max_cycle_gap_ms"]*1e6:
            raise ValueError("Release rest interval incomplete")

    check_stable(top, manifest["trial"]["sign"] * manifest["trial"]["amplitude"])
    check_stable(stopped)
    for r in passive:
        off = torque_off(int(r["statusword"]), int(r["current_permille"]))
        if (int(r["controlword"]) != 0 or int(r["mode_command"]) != 0
                or (r["phase"] == "release_transition" and off)
                or (r["phase"] != "release_transition" and not drive_disabled(int(r["statusword"])))
                or any(r[k] != "" for k in ("q_command_rad","velocity_command_rad_s","tracking_error_rad"))):
            raise ValueError("Invalid disabled-drive sample or transition")
    start, end = int(observed[0]["rx_ns"]), int(observed[-1]["rx_ns"])
    command = int(passive[0]["tx_ns"])
    if (not torque_off(int(observed[0]["statusword"]), int(observed[0]["current_permille"]))
            or not 0 <= start-command < DISABLE_TIMEOUT_S*1e9
            or not RELEASE_SECONDS*1e9 <= end-start <= RELEASE_SECONDS*1e9 + cfg["max_cycle_gap_ms"]*2e6):
        raise ValueError("Invalid torque-off trigger or observation window")
    measured = dict(
        disable_command_tx_ns=command, start_rx_ns=start, end_rx_ns=end,
        disabled_status_rx_ns=next(int(r["rx_ns"]) for r in passive if drive_disabled(int(r["statusword"]))),
        low_current_rx_ns=next(int(r["rx_ns"]) for r in passive if abs(int(r["current_permille"])) <= 1),
        peak_abs_current_A=max(abs(float(r["current_A"])) for r in observed),
        samples_above_zero_band=sum(abs(int(r["current_permille"])) > 1 for r in observed),
        settled_top_rad=float(top[-1]["q_relative_rad"]), reacquire_q_rad=float(stopped[-1]["q_relative_rad"]),
        start_q_rad=float(observed[0]["q_relative_rad"]), end_q_rad=float(observed[-1]["q_relative_rad"]),
        start_v_rad_s=float(observed[0]["velocity_rad_s"]), end_v_rad_s=float(observed[-1]["velocity_rad_s"]))
    if any(events.get(k) != v for k, v in measured.items()):
        raise ValueError("Release events differ from the raw feedback")
    stop_counts = int(stopped[-1]["position_raw"])
    if (any(int(r["target_counts"]) != stop_counts for r in reacquire)
            or int(reacquire[-1]["statusword"]) & 0x6f != 0x27 or int(reacquire[-1]["mode"]) != 8
            or int(returning[0]["target_counts"]) != stop_counts
            or int(returning[-1]["target_counts"]) != manifest["reference"]["down_counts"]):
        raise ValueError("Invalid measured reacquisition or return target")


def build_index(folders, source="hardware"):
    bench = current_bench()
    entries = {}
    reference = None
    profile_hashes = set()
    budget = None
    protocol = None
    legacy_timing = None
    for folder in map(Path, folders):
        folder = folder.resolve()
        manifest, samples = folder/"manifest.json", folder/"samples.csv"
        m = json.loads(manifest.read_text())
        if (m["source"], m["stage"], m["status"]) != (source, "active", "complete"):
            raise ValueError(f"Unusable run: {folder}")
        profile_hashes.add(m["profile_hash"])
        if not compatible_profile_hashes(profile_hashes):
            raise ValueError("Acquisition tolerances changed within the batch")
        captured = PROFILES.get(m["profile_hash"])
        if (captured is None or captured["device"] != bench.profile["device"] or m["profile"] != captured
                or digest(m["reference"]) != m["reference_hash"]):
            raise ValueError("Profile or reference changed")
        if reference is not None and m["reference_hash"] != reference:
            raise ValueError("Reference changed within the batch")
        reference = m["reference_hash"]
        if source == "hardware" and m.get("cleanup") != "restored":
            raise ValueError("Unconfirmed hardware cleanup")
        trial = m["trial"]
        version = m.get("protocol", "legacy_active_only")
        if version not in ("legacy_active_only", PROTOCOL) or (protocol is not None and protocol != version):
            raise ValueError("Incompatible release protocols within the batch")
        protocol = version
        lift = trial["name"] == "lift_and_drop"
        release = lift and version == PROTOCOL
        # Archives predating per-run release limits used 2.5 rad/s.
        passive_speed_limit = m["release"].get("speed_limit_rad_s", 2.5) if release else None
        if release and passive_speed_limit not in (2.5, 3.5, bench.release_speed_limit_rad_s):
            raise ValueError("Unknown recorded release speed limit")
        if version == PROTOCOL and m["passive_release"] != ("drive_disable" if lift else "not_scheduled"):
            raise ValueError("Invalid release designation")
        if budget is not None and budget != trial["speed_budget_rad_s"]:
            raise ValueError("Mixed speed budgets within the batch")
        budget = trial["speed_budget_rad_s"]
        planned_load = m["payload_kg"]
        if planned_load not in captured["payloads_kg"]:
            raise ValueError("Load was not configured in the recorded profile")
        # The first RI70 runs predate the loaded-angle field and used the 90° schedule.
        if captured["device"]["device_name"] == "CRA-RI70-80-PRO" and "release_angle_deg" not in trial:
            planned_load = 0
        scheduled = {t["trial_id"]:t for t in schedule("active", budget, payload_kg=planned_load, profile=captured)}
        number = trial["trial_id"]
        expected = scheduled[number]
        if trial.get("release_angle_deg") != expected.get("release_angle_deg"):
            raise ValueError("Unexpected release angle for this bench and load")
        if version == "legacy_active_only" and expected["time_scale"] != math.ceil(expected["time_scale"]):
            # Early high-speed archives used the original integer stretch.
            integer_scale = math.ceil(expected["time_scale"])
            timing = "integer" if trial["time_scale"] == integer_scale else "continuous"
            if legacy_timing is not None and legacy_timing != timing:
                raise ValueError("Mixed legacy trajectory timings within the batch")
            legacy_timing = timing
            if timing == "integer":
                expected = dict(expected, time_scale=integer_scale)
        key = m["payload_kg"], number
        if key in entries or key[0] not in bench.profile["payloads_kg"] or any(trial[k] != v for k,v in expected.items()):
            raise ValueError(f"Conflicting trial identity: {key}")
        zero = m["reference"]["down_counts"]
        scale = m["drive"]["current_scale_mA"] if source == "hardware" else captured.get("current_scale_mA", 62943)
        expected_wkc = m["drive"]["expected_wkc"] if source == "hardware" else 3
        prev = None
        first = last = body = 0
        phases = []
        release_rows = []
        limits = captured["active"]
        feedback_current_limit = limits.get("feedback_current_limit_a", limits["current_a"])
        with samples.open(newline="") as f:
            for r in csv.DictReader(f):
                phase = r["phase"]
                if not phases or phases[-1] != phase:
                    phases.append(phase)
                tx, rx, dc = (int(r[k]) for k in ("tx_ns", "rx_ns", "dc_ns"))
                stamp = (tx+rx)//2
                if (expected_wkc <= 0 or int(r["wkc"]) != expected_wkc or tx > rx or int(r["statusword"]) & 0x888
                        or (prev and (not 0 < stamp-prev[0] <= captured["max_cycle_gap_ms"]*1e6 or dc <= prev[1]))):
                    raise ValueError(f"Invalid PDO feedback or clock in {folder}")
                if (int(r["trial_id"]), r["trajectory"], int(r["repeat"]), int(r["sign"]), r["role"]) != (
                    number, expected["name"], expected["repeat"], expected["sign"], expected["role"]):
                    raise ValueError("Sample trial metadata mismatch")
                q, v, amps = (float(r[k]) for k in ("q_relative_rad", "velocity_rad_s", "current_A"))
                pos = int(r["position_raw"])
                passive = release and phase in PASSIVE
                if (not math.isclose(q, (pos-zero)*bench.rad_per_count, abs_tol=1e-12)
                        or (prev and not math.isclose(v,(pos-prev[2])*bench.rad_per_count/((stamp-prev[0])/1e9),abs_tol=1e-9))
                        or not math.isclose(amps, int(r["current_permille"])*scale/1e6, abs_tol=1e-12)
                        or not abs(v) <= (passive_speed_limit if passive else limits["speed_limit_rad_s"])
                        or not abs(amps) <= feedback_current_limit or not abs(q) <= limits["travel_rad"]
                        or (not passive and not abs(float(r["tracking_error_rad"])) <= limits["tracking_rad"])):
                    raise ValueError(f"Invalid physical sample in {folder}")
                prev = stamp, dc, pos
                if release and phase not in EXCITATION and phase not in ("stationary","enable","align","settle"):
                    release_rows.append(r)
                if phase in EXCITATION or phase in ("top_hold", "return_from_release"):
                    if int(r["controlword"]) != 31 or int(r["mode"]) != 8 or int(r["statusword"]) & 0x6f != 0x27:
                        raise ValueError("Drive not in enabled CSP throughout excitation")
                    if phase == "return_from_release" and abs(float(r["velocity_command_rad_s"])) > RETURN_SPEED+1e-9:
                        raise ValueError("Unexpected release return speed")
                if phase in EXCITATION:
                    first = first or stamp
                    last = stamp
                    body += phase == "body"
        required = ["stationary", "enable", "align", "entry", "body"]
        if release:
            required.append("top_hold")
            if "release_transition" in phases:
                required.append("release_transition")
            required.extend(["release", "release_settle", "reacquire", "return_from_release"])
        else:
            required.append("controlled_return" if lift else "exit")
        if phases != required+["settle"] or not body or abs((last-first)/1e9-duration(trial)) > .03:
            raise ValueError(f"Incomplete active excitation in {folder}")
        if release:
            check_release(release_rows, m)
        entries[key] = dict(folder=str(folder), samples_sha256=checksum(samples), manifest_sha256=checksum(manifest),
                            profile_hash=m["profile_hash"], current_limit_a=limits["current_a"],
                            feedback_current_limit_a=feedback_current_limit,
                            payload_kg=key[0], trial_id=number, trajectory=trial["name"], sign=trial["sign"],
                            repeat=trial["repeat"], role=trial["role"], has_release=release,
                            release_target_deg=trial["sign"]*math.degrees(trial["amplitude"]) if release else None,
                            release_quality=m.get("release") if release else None)
    if not entries:
        raise ValueError("No completed active trials")
    missing = {mass:sorted(set(scheduled)-{n for m,n in entries if m == mass}) for mass in bench.profile["payloads_kg"]}
    profile_hash = max(profile_hashes, key=lambda h: PROFILES[h]["profile"])
    return dict(source=source, protocol=protocol, profile_hash=profile_hash, reference_hash=reference, speed_budget_rad_s=budget,
                arm_mass_estimate_kg=bench.profile["arm_kg"], arm_mass_status=bench.profile["arm_mass_status"],
                missing_by_payload=missing, trials=[entries[k] for k in sorted(entries)])


def load_segments(index, *, synthetic=False):
    """Feed the returned list to Replay. Specify all six new model parameters in run(x)."""
    import numpy as np
    index_path = Path(index)
    data = json.loads(index_path.read_text())
    if data["source"] != ("synthetic" if synthetic else "hardware") or data["profile_hash"] not in PROFILES:
        raise ValueError("Unexpected dataset source/profile")
    result = []
    for item in data["trials"]:
        folder = Path(item["folder"])
        if data.get("folder_base") == "index_directory":
            folder = (index_path.parent / folder).resolve()
            item = dict(item, folder=str(folder))
        if (checksum(folder/"samples.csv") != item["samples_sha256"]
                or checksum(folder/"manifest.json") != item["manifest_sha256"]):
            raise ValueError(f"Reviewed data changed: {folder}")
        groups = {"excitation": []}
        if item.get("has_release"):
            groups["release"] = []
        with (folder/"samples.csv").open(newline="") as f:
            for r in csv.DictReader(f):
                if r["phase"] in EXCITATION:
                    groups["excitation"].append(r)
                elif r["phase"] == "release":
                    groups["release"].append(r)
        for phase, rows in groups.items():
            stamp = np.array([int(r["rx_ns"]) if phase == "release" else
                              (int(r["tx_ns"])+int(r["rx_ns"]))//2 for r in rows], dtype=np.int64)
            ts = (stamp-stamp[0])/1e9
            t = np.arange(0, ts[-1]+1e-9, .02)
            q, v, i = (np.array([float(r[k]) for r in rows]) for k in ("q_relative_rad","velocity_rad_s","current_A"))
            result.append(dict(item, arm_mass_estimate_kg=data["arm_mass_estimate_kg"], arm_mass_status=data["arm_mass_status"],
                               phase=phase, key=f"p{item['payload_kg']}_t{item['trial_id']:02}_{phase}",
                               t=t, q0=q[0], v0=v[0], q=np.interp(t,ts,q), v=np.interp(t,ts,v),
                               current_t=ts, current=i, duration_s=float(ts[-1]), trial_weight=1./len(groups)))
    return result
