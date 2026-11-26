"""TASK-028: platform-neutral, host-side common-workload protocol.

Everything here is host-only: it never opens a device unless a caller
explicitly constructs a hardware transport, and it contains no target
firmware, no flashing, no parameter writes, and no arming logic. See
docs/TASK-028_COMMON_WORKLOAD_PROTOCOL.md.
"""
