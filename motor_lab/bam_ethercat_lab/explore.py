"""Measure speed tracking over the complete signed BAM angle envelope."""
import contextlib
import csv
import json
from datetime import datetime, timezone
from pathlib import Path

from .campaign import Synthetic, digest, record, save
from .ethercat import hardware
from .plan import current_bench, preview


def assess(folder):
    """Average measured / commanded travel within each continuous high-speed window."""
    manifest = json.loads((folder/"manifest.json").read_text())
    trial = manifest["trial"]
    rules = manifest["profile"]["probe"]
    peak = trial["speed_rad_s"]
    quality = manifest["quality"]
    ratios = []
    start = end = None
    with (folder/"samples.csv").open(newline="") as f:
        for row in csv.DictReader(f):
            v = float(row["velocity_command_rad_s"])
            if row["phase"] == "range_sweep" and abs(v) >= .8*peak:
                point = float(row["q_command_rad"]), float(row["q_relative_rad"])
                if start is None:
                    start = point
                end = point
            elif start is not None:
                ratios.append((end[1]-start[1]) / (end[0]-start[0]))
                start = None
    pos_cap = neg_cap = rules["current_a"]
    if manifest["source"] == "hardware":
        drive = manifest["drive"]
        per_unit = drive["current_scale_mA"]/1e6
        pos_cap = drive["limits"]["0x60e0"]["applied"]*per_unit
        neg_cap = drive["limits"]["0x60e1"]["applied"]*per_unit
    low_i, high_i = quality["current_range_A"]
    current_fraction = max(high_i/pos_cap, -low_i/neg_cap)
    q_min, q_max = quality["position_range_rad"]
    checks = {
        "both_angles": min(-q_min, q_max) >= .97*trial["amplitude"],
        "four_speed_windows": len(ratios) == 4 and all(rules["min_speed_ratio"] <= r <= rules["max_speed_ratio"] for r in ratios),
        "tracking_error": (quality["max_tracking_error_rad"] <= rules["max_quality_error_rad"]
                           if "max_quality_error_rad" in rules else quality["max_tracking_error_rad"] < rules["tracking_rad"]),
        "current_margin": current_fraction <= rules["max_current_fraction"],
    }
    return dict(speed_rad_s=peak, folder=str(folder.resolve()), **quality,
                speed_ratios=ratios, current_limit_fraction=current_fraction, checks=checks, passed=all(checks.values()))


def explore(root, source, reference, payload, range_tiers=None):
    bench = current_bench()
    if range_tiers is not None and not 1 <= range_tiers <= len(bench.profile["probe"]["speeds_rad_s"]):
        raise ValueError("Requested number of range tiers is outside the configured schedule")
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    folder = Path(root) / source / f"explore_{stamp}_p{payload}"
    folder.mkdir(parents=True, exist_ok=False)
    path = folder/"summary.json"
    result = dict(source=source, profile_hash=bench.profile_hash, reference_hash=digest(reference),
                  payload_kg=payload, arm_mass_estimate_kg=bench.profile["arm_kg"], tiers=[], range_tiers=range_tiers,
                  highest_passed_speed_rad_s=None, status="running")
    save(path, result)
    print(path, flush=True)
    try:
        stages = ("jog", "probe") if range_tiers is None else ("probe",)
        for stage in stages:
            for trial in preview(stage)[:range_tiers]:
                result["last_attempt"] = dict(stage=stage, trial=trial["trial_id"], speed_rad_s=trial.get("speed_rad_s"))
                save(path, result)
                def connect(meta):
                    if source == "hardware":
                        return hardware(stage, reference, meta)
                    return contextlib.nullcontext(Synthetic(reference["down_counts"], payload))
                run = record(root, source, stage, trial, payload, reference, connect)
                if stage == "jog":
                    result["jog_record"] = str(run.resolve())
                else:
                    report = assess(run)
                    result["tiers"].append(report)
                    if not report["passed"]:
                        result["status"] = "stopped_at_quality_limit"
                        save(path, result)
                        print(json.dumps(report, ensure_ascii=False), flush=True)
                        return path
                    result["highest_passed_speed_rad_s"] = report["speed_rad_s"]
                save(path, result)
                print(run, flush=True)
        result["status"] = "complete"
    except BaseException as err:
        result.update(status="aborted", reason=f"{type(err).__name__}: {err}")
        raise
    finally:
        save(path, result)
    return path
