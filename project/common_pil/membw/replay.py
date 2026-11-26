#!/usr/bin/env python3
"""Deterministic replay of a cw-1.4.0 manifest's MB1 block from its raw log (TASK-034).

Recomputes delivered-load metrics and the independent-reference checksums from `co_runner/mb_events.jsonl` and reports
every difference from the committed manifest. Any difference means manifest and raw evidence disagree.
Usage: python3 -m common_pil.membw.replay <manifest.json> <run_dir>
"""
import argparse
import hashlib
import json
import sys
from pathlib import Path

from common_pil.membw import experiment as mbx
from common_pil.membw import metrics as mbm


def replay(manifest, run_dir, spec=None):
    spec = spec or mbx.spec()
    exp = manifest.get("experiment") or {}
    diffs = []
    if exp.get("matrix_id") == "mb-4":
        # PC3 has no co-runner log. Its positive-control evidence must still
        # replay from the immutable, independently copied Pi-side result.
        path = Path(run_dir) / "target/result.json"
        try:
            raw = path.read_bytes()
            target = json.loads(raw)
            artifacts = [a for a in manifest.get("source_artifacts", []) if a.get("name") == "target/result.json"]
            if len(artifacts) != 1 or artifacts[0]["sha256"] != hashlib.sha256(raw).hexdigest():
                diffs.append("target/result.json SHA-256 differs from the manifest")
            if target.get("positive_control") != exp.get("platform", {}).get("positive_control"):
                diffs.append("positive-control pulse evidence differs from target/result.json")
        except (OSError, ValueError, KeyError, TypeError) as exc:
            diffs.append(f"PC3 source result unusable: {exc}")
    co = exp.get("co_runner")
    if co is None:
        return diffs  # C0/PC3 have no co-runner block; flight side is replayed by analysis
    try:
        log = mbm.load_log(Path(run_dir) / "co_runner" / "mb_events.jsonl")
    except (OSError, mbm.MbLogError) as exc:
        return [f"raw co-runner log unusable: {exc}"]
    if log.sha256 != co["log_sha256"]:
        diffs.append("raw log SHA-256 differs from the manifest")
    if {a["name"]: a["sha256"] for a in co["source_artifacts"]}.get("co_runner/mb_events.jsonl") != log.sha256:
        diffs.append("manifest source_artifacts do not name this log")
    if json.loads(json.dumps(mbm.extract_metrics(log, spec))) != co["metrics"]:
        diffs.append("metrics differ from a replay of the raw log")
    c = mbm.verify_checksums(log, spec)
    for key in ("threads_checked", "mismatches", "reference_impl_sha256"):
        if c[key] != co["correctness"][key]:
            diffs.append(f"correctness.{key}: replay {c[key]!r} vs manifest {co['correctness'][key]!r}")
    if log.header["threads"] != co["threads"] or log.header["mode"] != co["mode"]:
        diffs.append("threads/mode differ between log header and manifest")
    return diffs


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("manifest")
    ap.add_argument("run_dir")
    a = ap.parse_args()
    diffs = replay(json.loads(Path(a.manifest).read_text()), a.run_dir)
    for d in diffs:
        print(f"replay: {d}", file=sys.stderr)
    print("replay: MB1 block reproduced from raw log" if not diffs else "replay: MISMATCH")
    return 1 if diffs else 0


if __name__ == "__main__":
    sys.exit(main())
