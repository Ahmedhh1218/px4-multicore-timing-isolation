"""Throughput metrics of the realistic companion workloads (TASK-041, design mb-5), recomputed from their raw logs.

VID: ffmpeg's -progress log (one key=value block per stats period of 1 s, ending with progress=continue|end). Block i
     is written about i seconds after GO; frames in the 20-300 s window = frame[block 300] - frame[block 20].
IMG: img_workload.py's JSON-lines log: a header, then one record per worker with per-second frame and late counts
     (second = whole seconds after GO).
The cost outcome is the delivered frame rate over the window as a fraction of the nominal rate.
"""
import hashlib
import json
from pathlib import Path

METRICS_VERSION = "app-metrics-1.0.0"


def _sha(raw):
    return hashlib.sha256(raw).hexdigest()


def vid_blocks(text):
    blocks, cur = [], {}
    for ln in text.splitlines():
        if "=" not in ln:
            continue
        k, v = ln.split("=", 1)
        cur[k.strip()] = v.strip()
        if k.strip() == "progress":
            blocks.append(cur)
            cur = {}
    return blocks


def _frame_at(samples, t):
    """Frames encoded at supervisor time t (s after GO), linearly interpolated between the bracketing 1 s samples."""
    for (t0, f0), (t1, f1) in zip(samples, samples[1:]):
        if t0 <= t <= t1:
            return f0 + (f1 - f0) * (t - t0) / (t1 - t0) if t1 > t0 else f0
    return None


def vid_metrics(path, nominal_fps, warmup_s=20, measure_s=280, samples_path=None):
    """VID throughput over the frozen window on the SUPERVISOR's clock (review r1, finding 7): frames encoded at 20 s and
    300 s after GO are interpolated from vid_samples.jsonl (the progress log's frame count, read every second by the
    supervisor). The progress log itself is bound by hash and supplies the drop/dup counters."""
    raw = Path(path).read_bytes()
    blocks = vid_blocks(raw.decode())
    sraw = Path(samples_path).read_bytes() if samples_path and Path(samples_path).is_file() else b""
    samples = [(x["t"], x["frame"]) for x in map(json.loads, sraw.decode().splitlines()) if x.get("frame") is not None]
    lo, hi = _frame_at(samples, warmup_s), _frame_at(samples, warmup_s + measure_s)
    covered = lo is not None and hi is not None
    fps = (hi - lo) / measure_s if covered else None
    return {"metrics_version": METRICS_VERSION, "app": "vid", "log_sha256": _sha(raw),
            "samples_sha256": _sha(sraw) if sraw else None, "nominal_fps": nominal_fps,
            "progress_blocks": len(blocks), "samples": len(samples),
            "window": {"warmup_s": warmup_s, "measure_s": measure_s, "covered": covered},
            "fps_in_window": fps, "fps_fraction": (fps / nominal_fps) if fps is not None else None,
            "drop_frames_final": int(blocks[-1].get("drop_frames", 0)) if blocks else None,
            "dup_frames_final": int(blocks[-1].get("dup_frames", 0)) if blocks else None}


def img_metrics(path, nominal_fps, warmup_s=20, measure_s=280):
    raw = Path(path).read_bytes()
    lines = [json.loads(x) for x in raw.decode().splitlines() if x.strip()]
    hdr, workers = lines[0], lines[1:]
    secs = range(warmup_s, warmup_s + measure_s)
    per_worker = []
    for w in workers:
        ps = {int(k): v for k, v in w["per_s"].items()}
        per_worker.append({"worker": w["worker"], "frames": sum(ps.get(s, {}).get("frames", 0) for s in secs),
                           "late": sum(ps.get(s, {}).get("late", 0) for s in secs), "features_total": w["features_total"],
                           "check_frames": w.get("check_frames"), "check_sha256": w.get("check_sha256")})
    frames = sum(p["frames"] for p in per_worker)
    nominal = nominal_fps * measure_s * len(per_worker)
    covered = hdr.get("wall_s", 0) >= warmup_s + measure_s and len(per_worker) == hdr.get("workers")
    return {"metrics_version": METRICS_VERSION, "app": "img", "log_sha256": _sha(raw), "nominal_fps": nominal_fps,
            "workers": per_worker, "window": {"warmup_s": warmup_s, "measure_s": measure_s, "covered": bool(covered)},
            "fps_in_window": frames / measure_s / max(1, len(per_worker)),
            "fps_fraction": frames / nominal if nominal else None,
            "late_fraction": (sum(p["late"] for p in per_worker) / frames) if frames else None}


def metrics(app, path, nominal_fps, warmup_s=20, measure_s=280):
    if app == "vid":
        return vid_metrics(path, nominal_fps, warmup_s, measure_s, Path(path).with_name("vid_samples.jsonl"))
    return img_metrics(path, nominal_fps, warmup_s, measure_s)
