#!/usr/bin/env python3
"""Recompute every armed-run metric from the raw event log (TASK-035).

    python3 -m common_pil.armed_replay RUN/events.jsonl.gz [--out metrics.json]
    python3 -m common_pil.armed_replay RUN/events.jsonl.gz --check-manifest RUN/manifest.json

The second form exits non-zero unless the recomputed metrics reproduce the
manifest exactly (log hash, scenario hash and every metric).
"""
import argparse
import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))

from common_pil import armed_spec  # noqa: E402
from common_pil.armed_events import load_armed_log  # noqa: E402
from common_pil.armed_manifest import verify_against_log  # noqa: E402
from common_pil.armed_metrics import extract_armed_metrics  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("--scenario", default=str(armed_spec.ARMED_SCENARIO_PATH))
    ap.add_argument("--out")
    ap.add_argument("--check-manifest")
    args = ap.parse_args(argv)
    spec = armed_spec.load_armed_scenario(args.scenario)
    if args.check_manifest:
        manifest = json.loads(Path(args.check_manifest).read_text(encoding="utf-8"))
        problems = verify_against_log(manifest, args.log, spec)
        print(json.dumps({"reproduces_manifest": not problems, "problems": problems}, indent=2))
        return 0 if not problems else 1
    metrics = extract_armed_metrics(load_armed_log(args.log), spec)
    text = json.dumps(metrics, indent=2, sort_keys=True, allow_nan=False) + "\n"
    if args.out:
        Path(args.out).write_text(text, encoding="utf-8")
    else:
        sys.stdout.write(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
