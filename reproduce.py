#!/usr/bin/env python3
"""@file reproduce.py
@brief Regenerate every frozen analysis output, figure and table of the study and compare it byte for byte.

Usage (from the repository root, Python 3.10 with the packages in requirements.txt):

    python3 reproduce.py            # run all checks
    python3 reproduce.py --list     # list the checks
    python3 reproduce.py fig-6      # run selected checks by name

Each check runs one command of the study's own code. Checks with a frozen output regenerate it into a temporary
directory and compare it with the committed file; the other checks are self-checking (figures, tables, the event-log
replay). The Experiment 2 analysis runs in exp2_frozen_code/, the code exactly as it was frozen before the experiment;
all other checks run in project/. A few files differ from the originals only by redaction of local account names and
internal notes; repro/hashmap_shim.py maps their digests back to the originals listed in REDACTION_MAP.tsv, so the
unchanged pinned-hash checks of the frozen code still apply. No other value is altered.
"""
import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent
RAW1 = "evidence/runs/task034"           # Experiment 1 raw runs (45)
RAW2 = "evidence/runs/task035/mx1-mx"    # Experiment 2 raw runs (16)

## (name, working tree, argv, {regenerated output: committed frozen output (relative to project/)}, description)
CHECKS = [
    ("exp1-analysis", "project",
     ["common_pil/membw/analyse_cli.py", "--design", "mb-4", "--stage", "matrix4", "--runs-dir", RAW1, "--out", "{tmp}/A"],
     {"{tmp}/A/analysis.json": "evidence/task034/matrix_v4/analysis.json",
      "{tmp}/A/per_run.csv": "evidence/task034/matrix_v4/per_run.csv"},
     "Experiment 1 analysis from the 45 raw runs (Table 2, Figs. 3-4)"),
    ("exp2-report", "exp2_frozen_code",
     ["-m", "common_pil.armed_matrix.analysis", "report", "--root", "{project}/" + RAW2, "--out", "{tmp}/B/report.json"],
     {"{tmp}/B/report.json": "evidence/task035/mx1/report.json"},
     "Experiment 2 frozen analysis from the 16 raw runs (Table 4, Table A.2, Fig. 5)"),
    ("input-cadence", "project",
     ["evidence/task040_k1/k1_sensor_cadence.py", "--root", RAW2, "--out", "{tmp}/k1.json"],
     {"{tmp}/k1.json": "evidence/task040_k1/k1_result.json"},
     "post hoc sensor-cadence and timescale check (Table 5)"),
    ("input-cadence-ext", "project",
     ["evidence/task040_k1/k1_extension.py", "--root", RAW2, "--k1", "evidence/task040_k1/k1_result.json",
      "--per-run", "evidence/task034/matrix_v4/per_run.csv", "--out", "{tmp}/k1x.json"],
     {"{tmp}/k1x.json": "evidence/task040_k1/k1_extension_result.json"},
     "extension of the cadence check to Experiment 1"),
    ("exp2-table", "project",
     ["-m", "common_pil.armed_matrix.c4_report", "check", "--report", "evidence/task035/mx1/report.json",
      "--out-dir", "evidence/task035/mx1/c4"], {},
     "complete frozen Experiment 2 table and paired-block figure"),
    ("event-replay", "project",
     ["-m", "common_pil.armed_replay", RAW2 + "/mx-b01-C0-a1/live/events.jsonl.gz",
      "--check-manifest", RAW2 + "/mx-b01-C0-a1/live/manifest.json"], {},
     "replay of one closed-loop event log against its manifest"),
    ("figs-1-2", "project", ["docs/paper1/make_arch.py", "check"], {}, "Figs. 1-2 (architecture, sequence)"),
    ("figs-3-4-5", "project", ["docs/paper1/make_figs.py", "check"], {}, "Figs. 3-5 and their plotted-data files"),
    ("fig-6", "project", ["docs/paper1/make_f4.py", "check", "--root", RAW2], {}, "Fig. 6 from the raw run"),
    ("tables", "project", ["docs/paper1/make_tables.py", "check"], {}, "Tables 3-5, A.1 and A.2"),
    ("runner-import", "project", ["-c", "import common_pil.membw_matrix_runner"], {}, "Experiment 1 run tool imports"),
]

RUNNER = ("import os, runpy, sys\n"
          "sys.path.insert(0, os.getcwd())\n"
          "argv = sys.argv[1:]\n"
          "if argv[0] == '-m':\n"
          "    sys.argv = argv[1:]; runpy.run_module(argv[1], run_name='__main__', alter_sys=True)\n"
          "elif argv[0] == '-c':\n"
          "    exec(compile(argv[1], '<check>', 'exec'), {'__name__': '__main__'})\n"
          "else:\n"
          "    sys.argv = argv; sys.path.insert(0, os.path.dirname(os.path.abspath(argv[0])))\n"
          "    runpy.run_path(argv[0], run_name='__main__')\n")


def run(check, tmp):
    """@brief Run one check; return True when it exits cleanly and every regenerated output matches."""
    name, tree, argv, outputs, _ = check
    argv = [x.replace("{tmp}", str(tmp)).replace("{project}", str(ROOT / "project")) for x in argv]
    env = dict(os.environ, PYTHONPATH=str(ROOT / "repro"), MPLBACKEND="Agg")
    p = subprocess.run([sys.executable, "-c", RUNNER, *argv], cwd=ROOT / tree, env=env, capture_output=True, text=True)
    ok = p.returncode == 0
    for got, frozen in outputs.items():
        g = Path(got.replace("{tmp}", str(tmp)))
        ok = ok and g.is_file() and g.read_bytes() == (ROOT / "project" / frozen).read_bytes()
    if not ok:
        print(p.stdout[-1000:], p.stderr[-2000:], sep="\n")
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("names", nargs="*", help="checks to run (default: all)")
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args()
    if a.list:
        for c in CHECKS:
            print(f"{c[0]:18s} {c[4]}")
        return 0
    chosen = [c for c in CHECKS if not a.names or c[0] in a.names]
    unknown = set(a.names) - {c[0] for c in CHECKS}
    if unknown:
        sys.exit(f"unknown check(s): {sorted(unknown)}")
    failed = []
    with tempfile.TemporaryDirectory() as tmp:
        for c in chosen:
            ok = run(c, Path(tmp))
            print(f"{'PASS' if ok else 'FAIL'}  {c[0]:18s} {c[4]}", flush=True)
            failed += [] if ok else [c[0]]
    print("all checks reproduce the frozen outputs" if not failed else f"FAILED: {failed}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
