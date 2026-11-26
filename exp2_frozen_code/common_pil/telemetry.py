"""Read-only telemetry decoding; the health definition matches TASK-027.

Required flags and ratio bounds are copied from run_hil_plant.py's
source-verified decode_estimator_status. Keep its hardware-qualified code
unchanged. NaN magnetic innovation is expected when no heading aid is fused.
"""
from pymavlink.dialects.v20 import common as mavlink2


def decode_estimator_status(msg):
    required = (mavlink2.ESTIMATOR_ATTITUDE | mavlink2.ESTIMATOR_VELOCITY_HORIZ |
                mavlink2.ESTIMATOR_POS_HORIZ_ABS)
    faults = mavlink2.ESTIMATOR_GPS_GLITCH | mavlink2.ESTIMATOR_ACCEL_ERROR
    flags_ok = (msg.flags & required) == required and not (msg.flags & faults)
    ratios_ok = all(0 <= x <= 1 for x in (msg.vel_ratio, msg.pos_horiz_ratio, msg.pos_vert_ratio))
    return {"flags": int(msg.flags), "healthy": bool(flags_ok and ratios_ok),
            "flags_ok": bool(flags_ok), "ratios_ok": bool(ratios_ok)}
