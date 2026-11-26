// Host-only regression cases for the PX4 POSIX HRT callout queue (TASK-035 amendment A2).
//
// Compiled three times against the same vendored pinned d6f12ad sources, differing only in drv_hrt.cpp:
//   pinned         : unmodified d6f12ad (the W1 binary's code)
//   upstream_only  : the HRT-lock part of upstream PX4 9b62a1701d alone
//   w11            : W1 patch 0012 (upstream HRT-lock part + the self-re-arm guard)
// Usage: hrt_cases <case>; prints one JSON line and exits (a spinning invoke thread is abandoned via _exit).
//
// Queue invariant checked after every case: the callout queue terminates (no cycle), holds no node twice, is in
// non-decreasing deadline order, its tail pointer is its last node, and its members are exactly the entries whose
// deadline is non-zero (an entry that believes it is queued must be queued; a lost entry never fires again).
#include HRT_SRC

#include <pthread.h>
#include <semaphore.h>
#include <unistd.h>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

static hrt_call C, L, E;
static std::string which;
static std::atomic<int> c_calls{0};
static sem_t helper_go;
static std::atomic<bool> helper_done{false};
static std::atomic<bool> helper_started{false};   // the helper is about to call hrt_cancel
static std::atomic<bool> helper_overlapped{false};   // the helper's hrt_* call returned while C's callout still ran

static void spin_us(unsigned us) { const hrt_abstime t0 = hrt_absolute_time(); while (hrt_absolute_time() < t0 + us) {} }
static void cb_nop(void *) {}

static void cb_C(void *)
{
	if (c_calls.fetch_add(1) != 0) { return; }

	if (which == "cross_thread") {
		// schedule_trampoline -> ScheduleNow wakes a WQ thread that re-arms C (ScheduleOnInterval) while the
		// callout is still in progress; give it up to 3 ms to try.
		sem_post(&helper_go);
		const hrt_abstime t0 = hrt_absolute_time();
		while (!helper_done && hrt_absolute_time() < t0 + 3000) {}

	} else if (which == "self_periodic") {
		spin_us(5);   // lands after invoke's `now`, the permanent-spin path
		hrt_call_every(&C, 0, 1000000, cb_C, nullptr);

	} else if (which == "self_periodic_same_us") {
		hrt_call_every(&C, 0, 1000000, cb_C, nullptr);   // may land in the same us: the lost-entry path

	} else if (which == "self_oneshot") {
		hrt_call_after(&C, 1000000, cb_C, nullptr);

	} else if (which == "self_delay") {
		hrt_call_delay(&C, 50000);   // the re-schedule mechanism drv_hrt.cpp documents for callouts

	} else if (which == "cancel_in_callout") {
		hrt_cancel(&C);

	} else if (which == "reentry_other") {
		hrt_call_after(&E, 5000, cb_nop, nullptr);   // same-thread re-entry: needs a recursive lock when held
		hrt_cancel(&L);

	} else if (which == "self_rearm_then_cancel") {
		hrt_call_every(&C, 0, 1000000, cb_C, nullptr);
		hrt_cancel(&C);

	} else if (which == "self_at_future") {
		hrt_call_at(&C, hrt_absolute_time() + 50000, cb_C, nullptr);

	} else if (which == "self_at_past") {
		hrt_call_at(&C, hrt_absolute_time() - 1000, cb_C, nullptr);   // due again at once, one-shot

	} else if (which == "other_rearm_then_cancel") {
		hrt_call_after(&E, 5000, cb_nop, nullptr);
		hrt_cancel(&E);

	} else if (which == "cancel_during_callout") {
		// ScheduledWorkItem destructor -> ScheduleClear -> hrt_cancel from another thread while this callout runs:
		// the object must not be freed before the callout has returned.
		// Handshake: wait (bounded) until the helper has started, then give its hrt_cancel up to 100 ms to return
		// while this callout still runs. Pinned (lock released here): it returns within microseconds. W1.1 / upstream
		// (lock held): it cannot return before this callout ends.
		sem_post(&helper_go);
		hrt_abstime t0 = hrt_absolute_time();
		while (!helper_started && hrt_absolute_time() < t0 + 1000000) {}
		t0 = hrt_absolute_time();
		while (!helper_done && hrt_absolute_time() < t0 + 100000) {}
		if (helper_done) { helper_overlapped = true; }
	}
}

static void *helper(void *)
{
	sem_wait(&helper_go);
	if (which == "cancel_during_callout") {
		helper_started = true;
		hrt_cancel(&C);
	} else {
		hrt_call_every(&C, 0, 1000000, cb_C, nullptr);
	}
	helper_done = true;
	return nullptr;
}

static std::atomic<bool> invoke_done{false};
static void *invoke_thread(void *) { hrt_call_invoke(); invoke_done = true; return nullptr; }
static std::atomic<bool> rearm_done{false};
static void *rearm_thread(void *) { hrt_call_after(&E, 10000, cb_nop, nullptr); rearm_done = true; return nullptr; }

static bool wait_flag(std::atomic<bool> &f, unsigned ms) { for (unsigned i = 0; i < ms && !f; ++i) { usleep(1000); } return f; }

static const char *nm(sq_entry_t *e) { return e == &C.link ? "C" : e == &L.link ? "L" : e == &E.link ? "E" : "?"; }

static bool queue_ok(std::string &desc)
{
	hrt_call *all[] = {&C, &L, &E};
	int seen[3] = {0, 0, 0};
	sq_entry_t *e = callout_queue.head, *last = nullptr;
	hrt_abstime prev_deadline = 0;
	bool ok = true;
	desc = "[";

	for (int steps = 0; e; ++steps, last = e, e = e->flink) {
		if (steps >= 16) { desc += " ...CYCLE"; ok = false; break; }
		desc += std::string(steps ? "," : "") + nm(e);
		hrt_call *c = reinterpret_cast<hrt_call *>(e);
		for (int i = 0; i < 3; ++i) { if (c == all[i]) { seen[i]++; } }
		if (c->deadline < prev_deadline) { ok = false; }
		prev_deadline = c->deadline;
	}

	desc += "]";
	if (ok && callout_queue.tail != last) { ok = false; desc += " (tail mismatch)"; }

	for (int i = 0; i < 3; ++i) {
		const int want = all[i]->deadline != 0 ? 1 : 0;
		if (seen[i] != want) { ok = false; desc += std::string(" ") + nm(&all[i]->link) + (seen[i] > 1 ? " twice" : seen[i] ? " stale" : " lost"); }
	}

	return ok;
}

int main(int argc, char **argv)
{
	which = argc > 1 ? argv[1] : "cross_thread";
	sem_init(&helper_go, 0, 0);
	hrt_init();
	hrt_call_every(&C, 0, 20000, cb_C, nullptr);       // due now (mag_bias_estimator's 20 ms period)
	hrt_call_every(&L, 3000, 3500, cb_nop, nullptr);    // logger-timer-like periodic
	hrt_call_after(&E, 10000, cb_nop, nullptr);         // pending one-shot backup (VehicleAngularVelocity)
	usleep(1000);

	pthread_t h, t, r;
	if (which == "cross_thread" || which == "cancel_during_callout") { pthread_create(&h, nullptr, helper, nullptr); }
	if (which == "rearm_after_invoke") { /* control: the same re-arm, but only after invoke has returned */ }

	pthread_create(&t, nullptr, invoke_thread, nullptr);
	const bool returned = wait_flag(invoke_done, 300);
	if (which == "rearm_after_invoke" && returned) { hrt_call_every(&C, 0, 1000000, cb_C, nullptr); }
	if (which == "cross_thread" || which == "cancel_during_callout") { wait_flag(helper_done, 300); }

	bool lock_free = false;
	std::string q = "null";
	bool ok = false;

	if (returned && ((which != "cross_thread" && which != "cancel_during_callout") || helper_done)) {
		ok = queue_ok(q);
		pthread_create(&r, nullptr, rearm_thread, nullptr);   // a WQ item re-arms its pending backup
		const bool rearmed = wait_flag(rearm_done, 300);
		std::string q2;
		ok = ok && rearmed && queue_ok(q2);
		q += " then " + q2;
	}

	// with the pinned code a spinning thread may hold the lock: report it (trylock from this thread)
#ifdef HRT_LOCK_IS_MUTEX
	lock_free = pthread_mutex_trylock(&_hrt_lock) == 0;
	if (lock_free) { pthread_mutex_unlock(&_hrt_lock); }
#else
	lock_free = sem_trywait(&_hrt_lock) == 0;
	if (lock_free) { sem_post(&_hrt_lock); }
#endif

	printf("{\"case\":\"%s\",\"variant\":\"%s\",\"invoke_returned\":%s,\"lock_free\":%s,\"queue_ok\":%s,"
	       "\"helper_overlapped_callout\":%s,\"queue\":\"%s\"}\n",
	       which.c_str(), HRT_VARIANT, returned ? "true" : "false", lock_free ? "true" : "false", ok ? "true" : "false",
	       helper_overlapped ? "true" : "false", q.c_str());
	fflush(stdout);
	_exit(0);
}
