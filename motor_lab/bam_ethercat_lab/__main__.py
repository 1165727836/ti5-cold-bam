"""EtherCAT cold BAM acquisition. Default command is an offline plan."""
import argparse
from datetime import datetime, timezone
import contextlib
import json
import math
from pathlib import Path
import signal
import statistics
import subprocess
import sys
import time

from .campaign import Synthetic, digest, record
from .ethercat import RX_MAP, TX_MAP, hardware
from .plan import (BENCHES, DEFAULT_MODEL, PROFILES, PROTOCOL, RELEASE_SECONDS,
                   compatible_profile_hashes, current_bench, preview, torque_off, use_model)


def read_info():
    profile = current_bench().profile
    p = subprocess.run(["sudo", "-n", "/usr/local/sbin/ti5-ec-info"], check=True, text=True, stdout=subprocess.PIPE)
    info = json.loads(p.stdout)
    obj = {k:v.get("value") for k,v in info["objects"].items()}
    for key, expected in profile["device"].items():
        if obj[key] != expected:
            raise ValueError(f"{key} mismatch: read {obj[key]!r}, expected {expected!r}")
    if (info["interface"] != profile["interface"] or info["slave_count"] != 1
            or info["initial_al_status"] != info["final_al_status"]
            or info["initial_al_status"] not in (1, 2)):
        raise ValueError("Interface, slave count or AL state differs")
    for name, idx, entries in (("rx", 0x1600, RX_MAP), ("tx", 0x1A00, TX_MAP)):
        assignment = info["pdo_assignments"][name]
        groups = assignment["maps"]
        if (assignment["count"]["value"] != 1 or len(groups) != 1 or groups[0]["value"] != idx
                or tuple(e["value"] for e in groups[0]["entries"]) != entries):
            raise ValueError(f"Unexpected {name} mapping")
    if (obj["fault_code"] != 0 or obj["error_register"] != 0 or obj["cia402_statusword"] & 0x8c
            or not obj["supported_drive_modes_mask"] & 0x80 or obj["motor_current_register_mA"] <= 0):
        raise ValueError("Drive preflight failed; inspect original reader output")
    if obj["motor_current_register_mA"] != profile.get("current_scale_mA", obj["motor_current_register_mA"]):
        raise ValueError("Drive current scaling differs from the model profile")
    return info, obj


def make_reference(path, label):
    bench = current_bench()
    profile = bench.profile
    observations = []
    for n in range(3):
        if n:
            time.sleep(.2)
        info, obj = read_info()
        if obj["cia402_statusword"] & 0x6f not in (0x40, 0x21, 0x23):
            raise ValueError("Drive feedback not ready for a downward reference; verify disabled cyclic position")
        observations.append(dict(time=info["time"], counts=obj["position_counts"], statusword=obj["cia402_statusword"],
                                 motor_velocity_raw=obj["motor_velocity_counts_per_s"], serial_number=obj["serial_number"]))
    counts = [r["counts"] for r in observations]
    if (len({r["serial_number"] for r in observations}) != 1 or
            (max(counts)-min(counts))*bench.rad_per_count > profile["stationary_drift_rad"]):
        raise ValueError("Unstable stationary reference readings")
    ref = dict(profile_hash=bench.profile_hash, source="hardware", unit_label=label, time=info["time"],
               serial_number=obj["serial_number"], down_counts=statistics.median(counts),
               stationary_sdo=observations)
    write_reference(path, ref)


def make_cyclic_reference(path, label):
    """Get the live output encoder from disabled PDOs after a fresh power-up."""
    bench = current_bench()
    frames = []
    metadata = {}
    with hardware("jog", None, metadata) as bus:
        # The first OP image may still contain the uninitialized statusword.
        for _ in range(math.ceil(1e9 / bench.cycle_ns)):
            fb = bus.cycle(0, bus.count, 0)
            if fb["statusword"] & 0x88c:
                raise ValueError("Drive enabled or reporting a fault at reference capture")
            if torque_off(fb["statusword"], fb["current_permille"]):
                break
        else:
            raise ValueError("Live disabled PDO feedback unavailable")
        for _ in range(math.ceil(.5e9 / bench.cycle_ns) + 1):
            fb = bus.cycle(0, bus.count, 0)
            if fb["statusword"] & 0x888 or not torque_off(fb["statusword"], fb["current_permille"]):
                raise ValueError("Expected disabled, fault-free drive with zero holding current")
            if frames:
                dt = (fb["rx_ns"] - frames[-1]["rx_ns"]) / 1e9
                dq = (fb["position_raw"] - frames[-1]["position_raw"]) * bench.rad_per_count
                if (dt <= 0 or fb["dc_ns"] <= frames[-1]["dc_ns"]
                        or abs(dq) > dt * bench.profile["settle_velocity_rad_s"]):
                    raise ValueError("Cyclic downward reference requires stationary, fresh feedback")
            frames.append(fb)
    counts = [f["position_raw"] for f in frames]
    if (max(counts) - min(counts)) * bench.rad_per_count > bench.profile["stationary_drift_rad"]:
        raise ValueError("Unstable cyclic downward reference")
    write_reference(path, dict(profile_hash=bench.profile_hash, source="hardware", unit_label=label,
                               time=datetime.now(timezone.utc).isoformat(),
                               serial_number=metadata["drive"]["serial_number"], down_counts=int(statistics.median(counts)),
                               stationary_pdo=dict(samples=len(frames), min_counts=min(counts), max_counts=max(counts),
                                                   first=frames[0], last=frames[-1])))


def write_reference(path, ref):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x") as f:
        json.dump(ref, f, ensure_ascii=False, indent=2)
        f.write("\n")


def load_reference(path):
    profile = current_bench().profile
    ref = json.loads(path.read_text())
    calibrated = PROFILES.get(ref["profile_hash"])
    frame_keys = ("device", "interface", "output_counts_per_rev", "fixture")
    if (calibrated is None or any(calibrated[k] != profile[k] for k in frame_keys)
            or ref["source"] != "hardware" or not ref["unit_label"]
            or ref["unit_label"] != profile.get("unit_label", ref["unit_label"])
            or type(ref["down_counts"]) is not int or not -(2**31) <= ref["down_counts"] < 2**31):
        raise ValueError("Invalid bench reference")
    return ref


def check_commissioning_record(folder, ref, payload):
    m = json.loads((folder/"manifest.json").read_text())
    if (not compatible_profile_hashes({m["profile_hash"], current_bench().profile_hash})
            or (m["source"], m["status"], m["payload_kg"], m["reference_hash"], m.get("cleanup"))
            != ("hardware", "complete", payload, digest(ref), "restored")):
        raise ValueError("Provide a completed hardware commissioning run for this reference, payload and profile")
    if m["stage"] == "probe":
        from .explore import assess
        if not assess(folder)["passed"]:
            raise ValueError("The full-range trial did not meet its tracking and motion criteria")
    elif m["stage"] != "jog":
        raise ValueError("Provide a jog or full-range probe record")


def payload_mass(text):
    mass = float(text)
    return int(mass) if mass.is_integer() else mass


def args_parser(selector):
    bench = current_bench()
    profile, data = bench.profile, bench.data
    p = argparse.ArgumentParser(description=__doc__, parents=[selector])
    sub = p.add_subparsers(dest="command")
    sub.add_parser("inspect", help="Use the installed read-only inventory command")
    ref = sub.add_parser("reference", help="Capture the manually aligned, supported downward encoder reference")
    ref.add_argument("--unit-label", required=True)
    ref.add_argument("--at-downward-rest", action="store_true", required=True)
    ref.add_argument("--out", required=True, type=Path)
    for name in ("plan", "simulate", "run"):
        a = sub.add_parser(name)
        a.add_argument("--stage", choices=("jog", "active") if name == "run" else ("jog", "probe", "active"), default="active" if name != "run" else None,
                       required=name == "run")
        a.add_argument("--payload-kg", type=payload_mass, choices=profile["payloads_kg"], default=0)
        selection = a.add_mutually_exclusive_group()
        selection.add_argument("--trial", type=int, help="Active trial number 1..16")
        selection.add_argument("--from-trial", type=int, choices=range(1, 17), metavar="N",
                               help="Start the active batch at N and continue through trial 16")
        a.add_argument("--speed-budget", type=float, choices=profile["probe"]["speeds_rad_s"],
                       help="Formal BAM speed budget in output rad/s")
        if name != "plan":
            a.add_argument("--out", type=Path, default=data)
        if name == "run":
            selection.add_argument("--all-trials", action="store_true", help="Run the full 16-trial active batch")
            a.add_argument("--reference", type=Path, required=True)
            a.add_argument("--commissioning-record", "--jog-record", type=Path,
                           help="Hardware jog/probe at this load (required for initial 0 kg commissioning)")
            a.add_argument("--enable-motion", action="store_true", required=True)
    probe = sub.add_parser("explore", help="Run a jog and measure full-range tracking at increasing speeds")
    action = probe.add_mutually_exclusive_group(required=True)
    action.add_argument("--enable-motion", action="store_true")
    action.add_argument("--simulate", action="store_true")
    bench_reference = data/"ref_down.json"
    if profile.get("reference_feedback") != "disabled_pdo":
        bench_reference = data/"ref_down_02.json" if (data/"ref_down_02.json").exists() else data/"ref_A.json"
    probe.add_argument("--reference", type=Path, default=bench_reference)
    probe.add_argument("--payload-kg", type=payload_mass, choices=profile["payloads_kg"], default=0)
    probe.add_argument("--range-tiers", type=int, choices=range(1, 1+len(profile["probe"]["speeds_rad_s"])),
                       help="Start directly at full range and run the first N speed tiers")
    probe.add_argument("--out", type=Path, default=data)
    rev = sub.add_parser("review", help="Validate active runs and index fit/validation trials")
    rev.add_argument("runs", type=Path, nargs="+")
    rev.add_argument("--synthetic", action="store_true")
    rev.add_argument("--out", type=Path, required=True)
    return p


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    selector = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    selector.add_argument("--model", choices=BENCHES, default=DEFAULT_MODEL, help="Acquisition bench model")
    selection, rest = selector.parse_known_args(argv)
    with use_model(selection.model):
        parser = args_parser(selector)
        parser.set_defaults(model=selection.model)
        args = parser.parse_args(rest or ["plan"])
        return dispatch(args)


def dispatch(args):
    bench = current_bench()
    profile = bench.profile
    if args.command == "inspect":
        info, obj = read_info()
        print(json.dumps(dict(interface=info["interface"], time=info["time"], **obj), ensure_ascii=False, indent=2))
        return
    if args.command == "reference":
        if not args.unit_label.strip():
            raise ValueError("Set the physical bench unit label")
        if args.unit_label != profile.get("unit_label", args.unit_label):
            raise ValueError(f"Expected nameplate serial {profile['unit_label']}")
        if profile.get("reference_feedback") == "disabled_pdo":
            make_cyclic_reference(args.out, args.unit_label)
        else:
            make_reference(args.out, args.unit_label)
        print(args.out)
        return
    if args.command == "review":
        from .review import build_index
        result = build_index(args.runs, "synthetic" if args.synthetic else "hardware")
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open("x") as f:
            json.dump(result, f, indent=2, ensure_ascii=False)
        print(args.out)
        return
    def interrupted(signum, frame):
        raise KeyboardInterrupt(f"Stop signal {signum}")
    if args.command == "explore":
        from .explore import explore
        ref = (dict(source="synthetic", down_counts=31415, profile_hash=bench.profile_hash)
               if args.simulate else load_reference(args.reference))
        old = signal.signal(signal.SIGTERM, interrupted)
        try:
            explore(args.out, "synthetic" if args.simulate else "hardware", ref, args.payload_kg, args.range_tiers)
        finally:
            signal.signal(signal.SIGTERM, old)
        return
    if args.speed_budget is not None and args.stage != "active":
        raise ValueError("--speed-budget applies to formal active BAM trials")
    rows = preview(args.stage, args.speed_budget, payload_kg=args.payload_kg)
    if args.trial is not None:
        rows = [row for row in rows if row["trial_id"] == args.trial]
        if not rows or args.stage != "active":
            raise ValueError("--trial selects active trials 1..16")
    if args.from_trial is not None:
        if args.stage != "active":
            raise ValueError("--from-trial applies to active trials")
        rows = [row for row in rows if row["trial_id"] >= args.from_trial]
    if args.command == "plan":
        p = profile
        print(json.dumps(dict(profile=p["profile"], stage=args.stage, arm_kg=p["arm_kg"], payload_kg=args.payload_kg,
                              limits=p[args.stage], start_tolerance_rad=p["start_tolerance_rad"],
                              settle_error_rad=p["settle_error_rad"], settle_timeout_s=p["settle_timeout_s"],
                              settle_time_s=p["settle_time_s"], settle_velocity_rad_s=p["settle_velocity_rad_s"],
                              cycle_ms=p["cycle_ms"], trials=rows,
                              max_q_deg=math.degrees(max(r["peak_q_rad"] for r in rows)),
                              max_v_rad_s=max(r["peak_v_rad_s"] for r in rows),
                              trajectory_s=sum(r["duration_s"] for r in rows),
                              release_observation_s=sum(r["release_observation_s"] for r in rows),
                              protocol=PROTOCOL, release_window_s=RELEASE_SECONDS,
                              release_speed_limit_rad_s=bench.release_speed_limit_rad_s), indent=2))
        return
    if args.command == "run":
        if args.all_trials and args.stage != "active":
            raise ValueError("--all-trials applies to a formal active batch")
        if args.stage == "active" and args.trial is None and args.from_trial is None and not args.all_trials:
            raise ValueError("Select --trial N, --from-trial N or --all-trials for formal motion")
        ref = load_reference(args.reference)
        if args.stage == "active":
            if args.commissioning_record:
                check_commissioning_record(args.commissioning_record, ref, args.payload_kg)
            elif args.payload_kg == profile["initial_payload_kg"]:
                raise ValueError("Initial 0 kg commissioning requires --commissioning-record")
        source = "hardware"
        def open_bus(meta):
            return hardware(args.stage, ref, meta)
    else:
        ref = dict(source="synthetic", down_counts=31415, profile_hash=bench.profile_hash)
        source = "synthetic"
        def open_bus(meta):
            return contextlib.nullcontext(Synthetic(ref["down_counts"], args.payload_kg))

    old = signal.signal(signal.SIGTERM, interrupted)
    try:
        for index, row in enumerate(rows):
            if index and source == "hardware":
                time.sleep(3)
            if source == "hardware":
                print(f"Trial {row['trial_id']:02d}: {row['name']} sign={row['sign']:+d}", flush=True)
            print(record(args.out, source, args.stage, row, args.payload_kg, ref, open_bus), flush=True)
    finally:
        signal.signal(signal.SIGTERM, old)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, RuntimeError, OSError, ImportError, subprocess.SubprocessError) as err:
        sys.exit(f"EC BAM: {err}")
