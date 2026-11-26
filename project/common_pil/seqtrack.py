"""Reorder-tolerant, digest-aware MAVLink sequence classification (TASK-034 correction, sequence tracker "rt-1").

Why this exists. PX4 stamps a message's sequence number from a per-channel counter with a plain read-modify-write
(`_mav_finalize_message_chan_send`: `buf[4] = status->current_tx_seq; ... status->current_tx_seq++;`) *before* it takes the
channel's send mutex. PX4's receiver thread (`MavlinkReceiver::run`) periodically sends PARAM_VALUE, MISSION_CURRENT and log
messages on the same channel as the main thread's streams. Two threads can therefore (a) draw consecutive numbers and transmit
them in swapped order, or (b) draw the *same* number, so two different messages share one value and the counter advances once.
Neither loses data. The frozen tracker (session.py, cw-events-2) keys on (sysid, compid), remembers only the last value, drops
the anomalous message, and counts every forward gap as lost frames even when the skipped value arrives a moment later.

What this tracker does differently, and what it refuses to excuse:
- a forward gap opens *pending* values; a value that arrives late inside `horizon_s` closes its gap (a late arrival, not a loss);
- a value still pending after `horizon_s`, or at close, is a **loss**;
- a repeated value is `same_seq_distinct_message` when its digest differs from every holder of that value seen inside the horizon
  (two different messages), and `byte_identical_duplicate` when the digest matches (a duplicated or retransmitted datagram);
- anything behind the expected value that is neither pending nor a recent holder is `unresolved_backward` (unexplained).
Channel identity is not on the wire, so a *different logical channel* using the same (sysid, compid) is not distinguishable here;
the caller must establish single-instance evidence from the target (`mavlink status`) before treating `same_seq_distinct_message`
as benign. `horizon_s` must keep the messages inside the horizon under 128 so the half-range rule stays unambiguous.
"""
from dataclasses import dataclass, field

IN_ORDER = "in_order"
FIRST = "first"
FORWARD_GAP = "forward_gap"
LATE_ARRIVAL = "late_arrival"
SAME_SEQ_DISTINCT = "same_seq_distinct_message"
BYTE_IDENTICAL_DUPLICATE = "byte_identical_duplicate"
UNRESOLVED_BACKWARD = "unresolved_backward"
BENIGN_KINDS = (FIRST, IN_ORDER, FORWARD_GAP, LATE_ARRIVAL, SAME_SEQ_DISTINCT)
MAX_HOLDERS_PER_VALUE = 4

# Messages PX4's *receiver thread* sends on the shared channel from `MavlinkReceiver::run()` (mission manager, parameter
# manager, log handler, FTP) or as replies handled there (PING, MESSAGE_INTERVAL, PARAM_*, MISSION_*), taken from
# the PX4 v1.17 source at d6f12ad1 (see docs/TASK-034_MEMORY_BANDWIDTH_INTERFERENCE_PROTOCOL.md section 9.4). The main thread
# sends the periodic streams (HIL_ACTUATOR_CONTROLS, HEARTBEAT, SYS_STATUS, ESTIMATOR_STATUS, ATTITUDE, ...). A sequence
# reorder or shared value is only explained by the two-sender race if at least one of the two messages belongs to this set.
# STATUSTEXT (a MavlinkStream) and COMMAND_ACK (also sent from the main loop) are deliberately NOT in the set: they cannot be
# shown to come from the other thread, so an event involving only them stays unexplained and blocks the run.
RECEIVER_THREAD_MESSAGE_TYPES = frozenset({
    "PARAM_VALUE", "PARAM_EXT_VALUE", "PARAM_EXT_ACK", "MISSION_CURRENT", "MISSION_ACK", "MISSION_COUNT", "MISSION_REQUEST",
    "MISSION_REQUEST_INT", "MISSION_ITEM", "MISSION_ITEM_INT", "MISSION_ITEM_REACHED", "LOG_ENTRY", "LOG_DATA",
    "FILE_TRANSFER_PROTOCOL", "PING", "MESSAGE_INTERVAL"})


def explained_by_two_sender_race(type_a, type_b):
    """True if at least one of the two messages is one PX4's receiver thread sends on the channel shared with the main thread."""
    return type_a in RECEIVER_THREAD_MESSAGE_TYPES or type_b in RECEIVER_THREAD_MESSAGE_TYPES


@dataclass
class Observation:
    kind: str
    key: tuple
    sequence: int
    expected: int | None
    missing_values: list = field(default_factory=list)   # forward_gap: the values now pending
    partner: dict | None = None                          # late/duplicate: the earlier message that explains it
    expired: list = field(default_factory=list)          # pending values that became losses at this observation:
                                                         # [{"value", "gap_detected_t", "opened_by"}]


class _State:
    def __init__(self):
        self.expected = None
        self.pending = {}     # value -> time the gap was detected
        self.holders = {}     # value -> list of dict(type, digest, t) inside the horizon
        self.lost = 0


class ReorderTolerantTracker:
    def __init__(self, horizon_s=0.5):
        if not 0 < horizon_s <= 1.0:
            raise ValueError("horizon_s must be in (0, 1] so fewer than 128 messages fit inside it")
        self.horizon_s = horizon_s
        self._s = {}
        self.counts = {}

    def _state(self, key):
        return self._s.setdefault(key, _State())

    def _expire(self, st, t):
        gone = [{"value": v, "gap_detected_t": t0, "opened_by": by} for v, (t0, by) in st.pending.items() if t - t0 > self.horizon_s]
        for g in gone:
            del st.pending[g["value"]]
            st.lost += 1
        return gone

    def _remember(self, st, seq, msg_type, digest, t):
        hs = [h for h in st.holders.get(seq, []) if t - h["t"] <= self.horizon_s]
        hs.append({"type": msg_type, "digest": digest, "t": t, "sequence": seq})
        st.holders[seq] = hs[-MAX_HOLDERS_PER_VALUE:]

    def observe(self, key, seq, msg_type, digest, t):
        st = self._state(key)
        expired = self._expire(st, t)
        if not 0 <= seq <= 255:
            raise ValueError("MAVLink sequence numbers are 0..255")
        obs = self._classify(st, key, seq, msg_type, digest, t)
        obs.expired = expired
        self.counts[obs.kind] = self.counts.get(obs.kind, 0) + 1
        return obs

    def _classify(self, st, key, seq, msg_type, digest, t):
        if st.expected is None:
            st.expected = (seq + 1) % 256
            self._remember(st, seq, msg_type, digest, t)
            return Observation(FIRST, key, seq, None)
        d = (seq - st.expected) % 256
        if d == 0:
            st.expected = (seq + 1) % 256
            self._remember(st, seq, msg_type, digest, t)
            return Observation(IN_ORDER, key, seq, seq)
        if d < 128:  # forward gap: the skipped values may still arrive (reorder) or be lost
            missing = [(st.expected + i) % 256 for i in range(d)]
            for v in missing:
                st.pending[v] = (t, msg_type)   # the message that revealed the gap (usually the sender that won the race)
            exp = st.expected
            st.expected = (seq + 1) % 256
            self._remember(st, seq, msg_type, digest, t)
            return Observation(FORWARD_GAP, key, seq, exp, missing_values=missing)
        # behind the expected value: late arrival, repeated value, or unexplained
        if seq in st.pending:
            t0, opened_by = st.pending.pop(seq)
            self._remember(st, seq, msg_type, digest, t)
            return Observation(LATE_ARRIVAL, key, seq, st.expected,
                               partner={"gap_detected_t": t0, "delay_s": t - t0, "type": opened_by})
        holders = [h for h in st.holders.get(seq, []) if t - h["t"] <= self.horizon_s]
        if holders:
            same = [h for h in holders if h["digest"] == digest]
            self._remember(st, seq, msg_type, digest, t)
            if same:
                return Observation(BYTE_IDENTICAL_DUPLICATE, key, seq, st.expected, partner=same[-1])
            return Observation(SAME_SEQ_DISTINCT, key, seq, st.expected, partner=holders[-1])
        return Observation(UNRESOLVED_BACKWARD, key, seq, st.expected)

    def close(self):
        """Pending values at close are losses. Returns {key: {'pending': [...], 'lost_total': n}}."""
        out = {}
        for key, st in self._s.items():
            pend = sorted(st.pending)
            out[key] = {"pending": pend, "pending_gap_detected_t": {v: st.pending[v][0] for v in pend},
                        "lost_total": st.lost + len(pend)}
        return out

    def lost_total(self):
        return sum(v["lost_total"] for v in self.close().values())
