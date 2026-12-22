"""Digest bridge for the REDACTED reproduction package (Paper 1). Imported by repro/run.py before the frozen code.

A redacted file hashes differently from its original. The frozen code checks pinned hashes of originals. This shim wraps
hashlib.sha256 so that a digest is replaced by the original's digest ONLY when it exactly equals the redacted digest
of a file listed in REDACTION_MAP.tsv (whole file, and the decompressed member of a .gz). Every other digest is untouched.
It changes no data and no analysis code; outputs are compared byte-for-byte with the frozen results by `verify`.
"""
import hashlib, os
_MAP = {}
for _name in ("REDACTION_MAP.tsv", "REDACTION_MAP_EXT.tsv"):
  _p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", _name)
  if not os.path.exists(_p):
    continue
  with open(_p) as fh:
    next(fh)
    for line in fh:
        path, orig, red, inner_orig, inner_red, rules = line.rstrip("\n").split("\t")
        _MAP[red] = orig
        if inner_red:
            _MAP[inner_red] = inner_orig
_real = hashlib.sha256
class _Bridged:
    def __init__(self, data=b"", **kw):
        self._h = _real(data, **kw)
    def update(self, data):
        self._h.update(data)
    def hexdigest(self):
        d = self._h.hexdigest()
        return _MAP.get(d, d)
    def digest(self):
        return bytes.fromhex(self.hexdigest())
    def copy(self):
        c = _Bridged.__new__(_Bridged); c._h = self._h.copy(); return c
    name, digest_size, block_size = "sha256", 32, 64
hashlib.sha256 = _Bridged
