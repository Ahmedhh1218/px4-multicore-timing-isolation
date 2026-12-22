#!/usr/bin/env python3
"""@file reproduce.py
@brief Regenerate every frozen analysis output, figure and table of the study and compare it byte for byte.

Usage (from the repository root, Python 3.10 with the packages in requirements.txt):

    python3 reproduce.py                    # run all checks (extension checks need the raw archives, see below)
    python3 reproduce.py --list             # list the checks
    python3 reproduce.py fig-6 e7           # run selected checks by name
    python3 reproduce.py --extract DIR      # verify the downloaded raw-log archives in DIR and unpack them into ext/raw
    python3 reproduce.py --extract DIR --archives exp7_raw.tar.xz   # one archive only (needs less disk space)

Version 1.0.0 checks (Experiments 1-2) run in project/ and exp2_frozen_code/ as before; their raw logs are in the
repository. Version 2.0.0 adds the extension checks (Experiments 3-10 and the replications R1-R4 on an NXP i.MX 8M Plus).
Each extension analysis runs in ext/code_<commit>/, the code exactly as it was at the commit that produced the published
result, and reads the raw logs from ext/raw/. Those raw logs (about 17 GB unpacked) are archived separately, one .tar.xz
per experiment (ext/RAW_ARCHIVES.tsv lists names, sizes and SHA-256 sums); without them the extension checks are skipped.

Exit status: 0 when every selected check ran and reproduced; 1 when any check failed; 2 when none failed but some
extension checks were skipped because ext/raw/ is absent (so a run that skips is never reported as full success).

A few files differ from the originals only by redaction of local account and host names; repro/hashmap_shim.py maps their
digests back to the originals listed in REDACTION_MAP.tsv and REDACTION_MAP_EXT.tsv, so the unchanged pinned-hash checks
of the frozen code still apply. No other value is altered.
"""
import argparse
import hashlib
import os
import shutil
import subprocess
import sys
import tarfile
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent
RAW1 = "evidence/runs/task034"           # Experiment 1 raw runs (45)
RAW2 = "evidence/runs/task035/mx1-mx"    # Experiment 2 raw runs (16)
EXT = ROOT / "ext"
EXT_RAW = EXT / "raw"

## (name, working tree, argv, {regenerated output: committed frozen output (relative to project/)}, description)
CHECKS = [
    ("exp1-analysis", "project",
     ["common_pil/membw/analyse_cli.py", "--design", "mb-4", "--stage", "matrix4", "--runs-dir", RAW1, "--out", "{tmp}/A"],
     {"{tmp}/A/analysis.json": "evidence/task034/matrix_v4/analysis.json",
      "{tmp}/A/per_run.csv": "evidence/task034/matrix_v4/per_run.csv"},
     "Experiment 1 analysis from the 45 raw runs"),
    ("exp2-report", "exp2_frozen_code",
     ["-m", "common_pil.armed_matrix.analysis", "report", "--root", "{project}/" + RAW2, "--out", "{tmp}/B/report.json"],
     {"{tmp}/B/report.json": "evidence/task035/mx1/report.json"},
     "Experiment 2 frozen analysis from the 16 raw runs"),
    ("input-cadence", "project",
     ["evidence/task040_k1/k1_sensor_cadence.py", "--root", RAW2, "--out", "{tmp}/k1.json"],
     {"{tmp}/k1.json": "evidence/task040_k1/k1_result.json"},
     "post hoc sensor-cadence and timescale check"),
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
    ("figs-1-2", "project", ["docs/paper1/make_arch.py", "check"], {}, "v1 Figs. 1-2 (architecture, sequence)"),
    ("figs-3-4-5", "project", ["docs/paper1/make_figs.py", "check"], {}, "v1 Figs. 3-5 and their plotted-data files"),
    ("fig-6", "project", ["docs/paper1/make_f4.py", "check", "--root", RAW2], {}, "v1 Fig. 6 from the raw run"),
    ("tables", "project", ["docs/paper1/make_tables.py", "check"], {}, "v1 Tables 3-5, A.1 and A.2"),
    ("runner-import", "project", ["-c", "import common_pil.membw_matrix_runner"], {}, "Experiment 1 run tool imports"),
]

## Extension checks (v2.0.0): (name, commit, argv, {regenerated output: frozen output under ext/frozen/}, description, env)
EXT_CHECKS = [
    ('e3', '81fce14', ['common_pil/membw/analyse_cli.py', '--design', 'mb-5', '--stage', 'matrix5', '--runs-dir', 'evidence/runs/task041', '--out', '{tmp}/E3'], {'{tmp}/E3/analysis.json': 'evidence/task041/matrix_v5/analysis.json', '{tmp}/E3/per_run.csv': 'evidence/task041/matrix_v5/per_run.csv'}, 'Experiment 3', {}),
    ('e3c', '8362f56', ['common_pil/membw/analyse_cli.py', '--design', 'mb-8', '--stage', 'matrix8', '--runs-dir', 'evidence/runs/task041c', '--out', '{tmp}/E3c'], {'{tmp}/E3c/analysis.json': 'evidence/task041c/matrix_v8/analysis.json', '{tmp}/E3c/per_run.csv': 'evidence/task041c/matrix_v8/per_run.csv'}, 'Experiment 3c', {}),
    ('e4', 'b49c2b6', ['-m', 'common_pil.armed_mx2.analyse_mx', 'evidence/runs/task042/MX', '{tmp}/E4'], {'{tmp}/E4/analysis.json': 'evidence/task042/MX/analysis.json', '{tmp}/E4/records.json': 'evidence/task042/MX/records.json'}, 'Experiment 4', {}),
    ('e5b', '4e3b428', ['common_pil/membw/analyse_cli.py', '--design', 'mb-9b', '--stage', 'matrix9', '--runs-dir', 'evidence/runs/task043/exp5b', '--out', '{tmp}/E5b'], {'{tmp}/E5b/analysis.json': 'evidence/task043/exp5b/matrix_v9b/analysis.json', '{tmp}/E5b/per_run.csv': 'evidence/task043/exp5b/matrix_v9b/per_run.csv'}, 'Experiment 5b', {}),
    ('e6c', '7035200', ['-m', 'common_pil.armed_mx2.analyse_mx3', 'evidence/runs/task043/exp6c/MX', '{tmp}/E6c'], {'{tmp}/E6c/analysis.json': 'evidence/task043/exp6c/MX/analysis.json', '{tmp}/E6c/records.json': 'evidence/task043/exp6c/MX/records.json'}, 'Experiment 6c', {}),
    ('e7', 'f35aada', ['common_pil/membw/analyse_cli.py', '--design', 'mb-10', '--stage', 'matrix10', '--runs-dir', 'evidence/runs/task043/exp7', '--out', '{tmp}/E7'], {'{tmp}/E7/analysis.json': 'evidence/task043/exp7/matrix_v10/analysis.json', '{tmp}/E7/per_run.csv': 'evidence/task043/exp7/matrix_v10/per_run.csv'}, 'Experiment 7', {}),
    ('e8d', '8f60874', ['-m', 'common_pil.armed_mx2.analyse_mx4', 'evidence/runs/task043/exp8d/MX', '{tmp}/E8d'], {'{tmp}/E8d/analysis.json': 'evidence/task043/exp8d/MX/analysis.json', '{tmp}/E8d/records.json': 'evidence/task043/exp8d/MX/records.json'}, 'Experiment 8d', {}),
    ('e9-is', '61483c1', ['-m', 'common_pil.armed_mx2.analyse_mx5', 'IS', 'evidence/runs/task043/exp9/IS', '{tmp}/E9IS'], {'{tmp}/E9IS/analysis.json': 'evidence/task043/exp9/IS/analysis.json', '{tmp}/E9IS/records.json': 'evidence/task043/exp9/IS/records.json'}, 'Experiment 9 (isolation stage)', {}),
    ('e9', 'a0ace0c', ['-m', 'common_pil.armed_mx2.analyse_mx5', 'MX', 'evidence/runs/task043/exp9/MX', '{tmp}/E9'], {'{tmp}/E9/analysis.json': 'evidence/task043/exp9/MX/analysis.json', '{tmp}/E9/records.json': 'evidence/task043/exp9/MX/records.json'}, 'Experiment 9', {}),
    ('e10', '5b78bc0', ['common_pil/membw/analyse_cli.py', '--design', 'mb-11', '--stage', 'matrix11', '--runs-dir', 'evidence/runs/task043/exp10_main', '--out', '{tmp}/E10'], {'{tmp}/E10/analysis.json': 'evidence/task043/exp10/matrix_v11/analysis.json', '{tmp}/E10/per_run.csv': 'evidence/task043/exp10/matrix_v11/per_run.csv'}, 'Experiment 10', {}),
    ('r1', '7eac342', ['common_pil/membw/analyse_cli.py', '--design', 'mb-8i', '--stage', 'matrix8i', '--runs-dir', 'evidence/runs/task043/imx8mp/r1', '--out', '{tmp}/R1'], {'{tmp}/R1/analysis.json': 'evidence/task043/imx8mp/r1/matrix_v8i/analysis.json', '{tmp}/R1/per_run.csv': 'evidence/task043/imx8mp/r1/matrix_v8i/per_run.csv'}, 'Replication R1 (Exp. 3c, i.MX 8M Plus)', {'TASK043_TARGET': 'imx8mp'}),
    ('r2', '4f01b81', ['common_pil/membw/analyse_cli.py', '--design', 'mb-10i', '--stage', 'matrix10i', '--runs-dir', 'evidence/runs/task043/imx8mp/r2', '--out', '{tmp}/R2'], {'{tmp}/R2/analysis.json': 'evidence/task043/imx8mp/r2/matrix_v10i/analysis.json', '{tmp}/R2/per_run.csv': 'evidence/task043/imx8mp/r2/matrix_v10i/per_run.csv'}, 'Replication R2 (Exp. 7, i.MX 8M Plus)', {'TASK043_TARGET': 'imx8mp'}),
    ('r3', '0ce1b79', ['-m', 'common_pil.armed_mx2.analyse_mx', '--design', 'mx2i-1', 'evidence/runs/task043/imx8mp/r3/MX', '{tmp}/R3'], {'{tmp}/R3/analysis.json': 'evidence/task043/imx8mp/r3/MX/analysis.json', '{tmp}/R3/records.json': 'evidence/task043/imx8mp/r3/MX/records.json'}, 'Replication R3 (Exp. 4, i.MX 8M Plus)', {'TASK043_TARGET': 'imx8mp'}),
    ('r4', 'b5d2b45', ['common_pil/membw/analyse_cli.py', '--design', 'mb-11i', '--stage', 'matrix11i', '--runs-dir', 'evidence/runs/task043/imx8mp/r4', '--out', '{tmp}/R4'], {'{tmp}/R4/analysis.json': 'evidence/task043/imx8mp/r4/matrix_v11i/analysis.json', '{tmp}/R4/per_run.csv': 'evidence/task043/imx8mp/r4/matrix_v11i/per_run.csv'}, 'Replication R4 (Exp. 10, i.MX 8M Plus)', {'TASK043_TARGET': 'imx8mp'}),
]
RAW_LINKS = ['task041', 'task041c', 'task042', 'task043/exp10_main', 'task043/exp5b', 'task043/exp6c', 'task043/exp7', 'task043/exp8d', 'task043/exp9', 'task043/imx8mp']   # raw subdirectories linked into each code tree as evidence/runs/<path>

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


def _run(argv, cwd, env, outputs, frozen_root, tmp):
    argv = [x.replace("{tmp}", str(tmp)).replace("{project}", str(ROOT / "project")) for x in argv]
    env = dict(os.environ, PYTHONPATH=str(ROOT / "repro"), MPLBACKEND="Agg", **env)
    p = subprocess.run([sys.executable, "-c", RUNNER, *argv], cwd=cwd, env=env, capture_output=True, text=True)
    ok = p.returncode == 0
    for got, frozen in outputs.items():
        g = Path(got.replace("{tmp}", str(tmp)))
        ok = ok and g.is_file() and g.read_bytes() == (frozen_root / frozen).read_bytes()
    if not ok:
        print(p.stdout[-1000:], p.stderr[-2000:], sep="\n")
    return ok


def run(check, tmp):
    """@brief Run one v1 check; return True when it exits cleanly and every regenerated output matches."""
    name, tree, argv, outputs, _ = check
    return _run(argv, ROOT / tree, {}, outputs, ROOT / "project", tmp)


def run_ext(check, tmp):
    """@brief Run one extension check in a temporary copy of its code tree, with the raw logs linked in."""
    name, commit, argv, outputs, _, env = check
    work = Path(tmp) / f"code_{commit}"
    if not work.exists():
        shutil.copytree(EXT / f"code_{commit}", work)
        for sub in RAW_LINKS:
            src = EXT_RAW / "evidence" / "runs" / sub
            if src.exists():
                link = work / "evidence" / "runs" / sub
                link.parent.mkdir(parents=True, exist_ok=True)
                link.symlink_to(src)
    return _run(argv, work, env, outputs, EXT / "frozen", tmp)


def _check_dest(rel):
    """@brief Refuse a destination under ext/raw whose existing components include a symlink."""
    cur = EXT_RAW
    for part in Path(rel).parts:
        if cur.is_symlink():
            sys.exit(f"refusing: {cur} is a symlink")
        cur = cur / part
    if cur.is_symlink():
        sys.exit(f"refusing: {cur} is a symlink")
    return cur


def extract(src, only=None):
    """@brief Verify the archives listed in ext/RAW_ARCHIVES.tsv (or only the named ones) and unpack them into ext/raw.

    Every selected archive is hash-checked and member-checked first, then unpacked into a fresh staging directory;
    only when all of them have unpacked, and every destination path has been checked, are their files moved into ext/raw,
    so a failed check leaves ext/raw unchanged.
    """
    rows = [r.split("\t") for r in (EXT / "RAW_ARCHIVES.tsv").read_text().splitlines()[1:]]
    if only:
        unknown = set(only) - {r[0] for r in rows}
        if unknown:
            sys.exit(f"unknown archive(s): {sorted(unknown)}")
        rows = [r for r in rows if r[0] in only]
    for name, label, nfiles, _, want in rows:
        path = Path(src) / name
        if not path.is_file():
            sys.exit(f"missing archive {path} ({label})")
        h = hashlib.sha256()
        with path.open("rb") as fh:
            for chunk in iter(lambda: fh.read(1 << 20), b""):
                h.update(chunk)
        if h.hexdigest() != want:
            sys.exit(f"{name}: SHA-256 differs from ext/RAW_ARCHIVES.tsv")
    if EXT_RAW.is_symlink():
        sys.exit(f"refusing: {EXT_RAW} is a symlink")
    with tempfile.TemporaryDirectory(dir=EXT, prefix=".raw_staging_") as stage:
        moves = []
        for name, label, nfiles, _, _ in rows:
            with tarfile.open(Path(src) / name, "r:xz") as tf:
                members = tf.getmembers()
                if any(m.name.startswith(("/", "..")) or ".." in Path(m.name).parts or not m.isfile() for m in members):
                    sys.exit(f"{name}: unexpected member path or type")
                if len(members) != int(nfiles):
                    sys.exit(f"{name}: {len(members)} members, ext/RAW_ARCHIVES.tsv lists {nfiles}")
                tf.extractall(stage, members=members)
            moves += [m.name for m in members]
            print(f"verified {name}: {nfiles} files ({label})", flush=True)
        dests = [(rel, _check_dest(rel)) for rel in moves]   # every destination checked before any file moves
        for rel, dest in dests:
            dest.parent.mkdir(parents=True, exist_ok=True)
            os.replace(Path(stage) / rel, dest)
    print(f"unpacked {len(rows)} archive(s) into {EXT_RAW}", flush=True)
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("names", nargs="*", help="checks to run (default: all)")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--extract", metavar="DIR", help="verify and unpack the raw-log archives found in DIR")
    ap.add_argument("--archives", nargs="*", help="with --extract: unpack only these archives")
    a = ap.parse_args()
    if a.extract:
        return extract(a.extract, a.archives)
    if a.list:
        for c in CHECKS:
            print(f"{c[0]:18s} {c[4]}")
        for c in EXT_CHECKS:
            print(f"{c[0]:18s} {c[4]} [extension]")
        return 0
    names = {c[0] for c in CHECKS} | {c[0] for c in EXT_CHECKS}
    unknown = set(a.names) - names
    if unknown:
        sys.exit(f"unknown check(s): {sorted(unknown)}")
    have_raw = EXT_RAW.is_dir()
    failed, skipped = [], []
    with tempfile.TemporaryDirectory() as tmp:
        for c in CHECKS:
            if a.names and c[0] not in a.names:
                continue
            ok = run(c, Path(tmp))
            print(f"{'PASS' if ok else 'FAIL'}  {c[0]:18s} {c[4]}", flush=True)
            failed += [] if ok else [c[0]]
        for c in EXT_CHECKS:
            if a.names and c[0] not in a.names:
                continue
            if not have_raw:
                skipped.append(c[0])
                print(f"SKIP  {c[0]:18s} {c[4]} (raw archives not unpacked; see --extract)", flush=True)
                continue
            ok = run_ext(c, Path(tmp))
            print(f"PASS  {c[0]:18s} {c[4]}" if ok else f"FAIL  {c[0]:18s} {c[4]}", flush=True)
            failed += [] if ok else [c[0]]
    if failed:
        print(f"FAILED: {failed}")
    elif skipped:
        print(f"all run checks reproduce the frozen outputs; {len(skipped)} extension checks skipped (no raw logs)")
    else:
        print("all checks reproduce the frozen outputs")
    return 1 if failed else (2 if skipped else 0)


if __name__ == "__main__":
    sys.exit(main())
