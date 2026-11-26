# Loaded by every Python process started with PYTHONPATH=<package>/repro (including subprocesses of the frozen code).
import os
if os.path.exists(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "REDACTION_MAP.tsv")):
    import hashmap_shim  # noqa: F401
