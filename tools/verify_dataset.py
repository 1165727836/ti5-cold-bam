"""Verify the released raw files, trial selection and fit provenance using the standard library."""
import csv
import hashlib
import json
from collections import defaultdict
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "data"


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def verify():
    hashes = {}
    for line in (DATA / "SHA256SUMS").read_text().splitlines():
        expected, name = line.split("  ", 1)
        if name in hashes or sha256(DATA / name) != expected:
            raise ValueError(f"Checksum mismatch or duplicate entry: {name}")
        hashes[name] = expected
    actual = {p.relative_to(DATA).as_posix() for p in DATA.rglob("*") if p.is_file()}
    if actual != hashes.keys() | {"SHA256SUMS"}:
        raise ValueError("Data directory and checksum inventory differ")

    trials = defaultdict(set)
    sample_count = 0
    releases = 0
    with (DATA / "trials.csv").open(encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            group = row["model"], float(row["payload_kg"])
            trial = int(row["trial_id"])
            if trial in trials[group] or row["role"] != ("fit" if trial <= 8 else "validation"):
                raise ValueError(f"Trial identity or role mismatch: {group}, {trial}")
            trials[group].add(trial)
            for kind in ("samples", "manifest"):
                if hashes[row[kind + "_path"]] != row[kind + "_sha256"]:
                    raise ValueError(f"Trial digest mismatch: {row[kind + '_path']}")
            record = json.loads((DATA / row["manifest_path"]).read_bytes())
            if (record["source"], record["stage"], record["status"], record["cleanup"]) != (
                "hardware", "active", "complete", "restored"
            ):
                raise ValueError(f"Unexpected trial state: {row['manifest_path']}")
            with (DATA / row["samples_path"]).open("rb") as samples:
                count = sum(1 for _ in samples) - 1
            if count != int(row["samples"]):
                raise ValueError(f"Sample count mismatch: {row['samples_path']}")
            sample_count += count
            releases += int(row["trajectory"] == "lift_and_drop")

    models = sorted({model for model, mass in trials})
    if len(models) != 6 or sample_count != 2308491 or releases != 72:
        raise ValueError("Unexpected experiment coverage")
    for model in models:
        conditions = json.loads((DATA / model / "conditions.json").read_bytes())
        loads = {mass for name, mass in trials if name == model}
        if len(loads) != 3 or loads != set(conditions["payloads_kg"]):
            raise ValueError(f"Load mismatch: {model}")
        if any(trials[model, mass] != set(range(1, 17)) for mass in loads):
            raise ValueError(f"Incomplete trial sequence: {model}")
        fit = json.loads((ROOT / "results" / model / "result.json").read_bytes())
        if (fit["index_sha256"], fit["conditions_sha256"]) != (
            hashes[f"{model}/index.json"], hashes[f"{model}/conditions.json"]
        ):
            raise ValueError(f"Fit provenance mismatch: {model}")
    print(f"{len(hashes)} files verified. 6 motors, 288 complete trials, {sample_count:,} samples, {releases} releases.")


if __name__ == "__main__":
    verify()
