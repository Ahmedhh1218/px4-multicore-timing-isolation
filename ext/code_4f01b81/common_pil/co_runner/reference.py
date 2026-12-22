"""Independent Python reference of the CR1 job (spec cr-spec-1).

Written from the specification, not translated line by line from cr1.c, and
using numpy plus hashlib as the trusted SHA-256, so agreement with the C
binary is evidence that the binary computes the specified function. Every
constant is read from cr1_spec.json.
"""
import hashlib
import json
from pathlib import Path

import numpy as np

SPEC_PATH = Path(__file__).with_name("cr1_spec.json")
M32 = 0xFFFFFFFF


def load_spec(path=SPEC_PATH):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def _mix_scalar(x):
    x &= M32
    x ^= x >> 16
    x = (x * 0x7FEB352D) & M32
    x ^= x >> 15
    x = (x * 0x846CA68B) & M32
    x ^= x >> 16
    return x


def _mix_array(x):
    x = x.astype(np.uint32)
    x ^= x >> np.uint32(16)
    x *= np.uint32(0x7FEB352D)
    x ^= x >> np.uint32(15)
    x *= np.uint32(0x846CA68B)
    x ^= x >> np.uint32(16)
    return x


def job_seed(seed, w, k):
    return _mix_scalar(seed ^ _mix_scalar(w * 0x9E3779B1 + 0x1234567) ^ _mix_scalar(k + 0x7F4A7C15))


def sign_frame(key, header, payload, crc, link_id, timestamp48):
    """MAVLink-2 signature: first 6 bytes of SHA-256(key + header incl. magic + payload + CRC + link id + 48-bit timestamp).

    Verified against pymavlink's own signer by the tests. The CRC bytes CR1 feeds in are synthetic, not X.25.
    """
    tail = bytes([link_id]) + timestamp48.to_bytes(8, "little")[:6]
    return hashlib.sha256(key + header + payload + crc + tail).digest()[:6]


def signatures(p, w, k):
    seed = job_seed(p["SEED"], w, k)
    key = bytes(_mix_scalar(p["SEED"] ^ ((i * 0x01000193 + 0xC0FFEE) & M32)) & 0xFF for i in range(32))
    sigs = []
    for f in range(p["SIGN_FRAMES"]):
        frame_no = k * p["SIGN_FRAMES"] + f
        hdr = bytes([0xFD, p["PAYLOAD_LEN"], 0x01, 0x00, frame_no & 0xFF, 1, 1, 30, 0, 0])
        payload = bytes(_mix_scalar(seed ^ (((f + 1) * 0x9E3779B1) & M32) ^ ((j * 0x85EBCA6B) & M32)) >> 24
                        for j in range(p["PAYLOAD_LEN"]))
        c = _mix_scalar(seed ^ 0xA5A5A5A5 ^ f)
        crc = bytes([c & 0xFF, (c >> 8) & 0xFF])
        ts = frame_no * 1667 + w
        sigs.append(sign_frame(key, hdr, payload, crc, 0, ts))
    return sigs


def job_digest(p, w, k):
    """Return the 8-byte job digest as 16 lowercase hex characters."""
    W, H = p["FRAME_W"], p["FRAME_H"]
    seed = job_seed(p["SEED"], w, k)
    idx = np.arange(W * H, dtype=np.uint32)
    h = _mix_array(np.uint32(seed) + idx * np.uint32(0x9E3779B9))
    yy, xx = np.divmod(np.arange(W * H, dtype=np.int64), W)
    frame = ((((xx + 3 * k) ^ yy) & 0xF0) | (h >> np.uint32(28)).astype(np.int64)).reshape(H, W)
    f = frame.astype(np.int64)
    gx = (f[:-2, 2:] + 2 * f[1:-1, 2:] + f[2:, 2:]) - (f[:-2, :-2] + 2 * f[1:-1, :-2] + f[2:, :-2])
    gy = (f[2:, :-2] + 2 * f[2:, 1:-1] + f[2:, 2:]) - (f[:-2, :-2] + 2 * f[:-2, 1:-1] + f[:-2, 2:])
    mag = np.zeros((H, W), dtype=np.int64)
    mag[1:-1, 1:-1] = np.abs(gx) + np.abs(gy)
    edge_count = int((mag >= p["EDGE_THR"]).sum())
    mag_sum = int(mag.sum()) & M32
    bw, bh = p["BLOCK_W"], p["BLOCK_H"]
    gh, gw = H // bh, W // bw
    score = mag.reshape(gh, bh, gw, bw).sum(axis=(1, 3)).reshape(-1)
    n = gh * gw
    thr = int(np.sort(score)[(n * (100 - p["OCC_PERCENT"])) // 100])
    blocked = (score > thr)
    blocked[0] = False
    blocked[-1] = False
    occupied = int(blocked.sum())
    dist = [-1] * n
    dist[0] = 0
    queue, head = [0], 0
    blk = blocked.tolist()
    while head < len(queue):
        c = queue[head]
        head += 1
        cy, cx = divmod(c, gw)
        for dy, dx in ((-1, 0), (0, 1), (1, 0), (0, -1)):
            ny, nx = cy + dy, cx + dx
            if 0 <= ny < gh and 0 <= nx < gw:
                m = ny * gw + nx
                if not blk[m] and dist[m] < 0:
                    dist[m] = dist[c] + 1
                    queue.append(m)
    words = [edge_count, occupied, dist[n - 1] & M32, len(queue), mag_sum]
    rec = b"".join(x.to_bytes(4, "little") for x in words) + b"".join(signatures(p, w, k))
    return hashlib.sha256(rec).digest()[:8].hex()
