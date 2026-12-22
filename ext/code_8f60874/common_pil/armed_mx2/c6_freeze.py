"""TASK-043 Experiment 8, controller amendment mx4-1/c6 (plan 47, review r2): the freeze record every entry point checks
(host: evidence3.controller_amendment; Pi: pi_session2.load_controller and train_bench6_pi). Stdlib only (staged flat on
the Pi with the c6 sources). A c6 amendment may run only if its structured verdict is exactly READY_VERDICT and its
freeze time is a valid UTC timestamp; a candidate (any other verdict) is refused everywhere."""
from datetime import datetime

READY_VERDICT = "READY TO RE-RUN"


def freeze_record_problem(doc):
    """None if the amendment's freeze record is final, else the reason it is not."""
    verdict, frozen = doc.get("review_verdict"), doc.get("frozen_utc")
    if verdict != READY_VERDICT:
        return f"review_verdict is {verdict!r}, not {READY_VERDICT!r}"
    if not isinstance(frozen, str):
        return f"frozen_utc is {frozen!r}"
    try:
        datetime.strptime(frozen, "%Y-%m-%dT%H:%MZ")
    except ValueError:
        return f"frozen_utc {frozen!r} is not a valid UTC time (YYYY-MM-DDTHH:MMZ)"
    if not doc.get("review"):
        return "review record missing"
    return None
