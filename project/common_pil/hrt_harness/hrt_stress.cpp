// Host-only threaded stress of the PX4 POSIX HRT callout queue (TASK-035 amendment A2). No forced interleaving.
//
// Models the W1 runtime lock nesting exactly as pinned WorkQueue.cpp does it:
//   HRT thread   : loops on hrt_tim_isr(); the callout for C is schedule_trampoline -> ScheduleNow ->
//                  WorkQueue::Add = take _qlock (a semaphore), push, release, SignalWorkerThread (sem_post).
//                  Under W1.1 this runs with _hrt_lock held.
//   lp_default   : WorkQueue::Run = take _qlock, pop, release, then Run(): re-arm its own periodic C with
//                  hrt_call_every() (MagBiasEstimator / GyroCalibration on every arm edge; here on every run).
//   rate_ctrl    : re-arms a 10 ms one-shot backup every ~1 ms (VehicleAngularVelocity::Run).
//   L            : an independent periodic entry (logger timer); must keep firing.
// Faults: STALL (the HRT loop or a re-arm makes no progress for 1 s: a spin or a deadlock) or LOST ENTRY.
// Usage: hrt_stress <seconds>; prints one JSON line.
#include HRT_SRC

#include <pthread.h>
#include <semaphore.h>
#include <unistd.h>
#include <atomic>
#include <cstdio>
#include <cstdlib>

static hrt_call C, L, E;
static sem_t qlock, process_lock;
static std::atomic<int> queued{0};
static std::atomic<unsigned long> n_hrt{0}, n_wq{0}, n_rate{0}, n_L{0};

static void cb_C(void *)   // WorkQueue::Add
{
	sem_wait(&qlock);
	queued++;
	sem_post(&qlock);
	int v;
	if (sem_getvalue(&process_lock, &v) == 0 && v <= 0) { sem_post(&process_lock); }
}
static void cb_L(void *) { n_L++; }
static void cb_nop(void *) {}

static void *hrt_thread(void *) { for (;;) { hrt_tim_isr(nullptr); n_hrt++; usleep(50); } return nullptr; }
static void *wq_thread(void *)   // WorkQueue::Run
{
	bool fast = false;
	for (;;) {
		sem_wait(&process_lock);
		sem_wait(&qlock);
		while (queued > 0) {
			queued--;
			sem_post(&qlock);   // work_unlock() before Run()
			fast = !fast;
			hrt_call_every(&C, 0, fast ? 1000 : 1500, cb_C, nullptr);
			n_wq++;
			sem_wait(&qlock);
		}
		sem_post(&qlock);
	}
	return nullptr;
}
static void *rate_thread(void *) { for (;;) { hrt_call_after(&E, 10000, cb_nop, nullptr); n_rate++; usleep(1000); } return nullptr; }

int main(int argc, char **argv)
{
	const double duration_s = argc > 1 ? atof(argv[1]) : 5.0;
	sem_init(&qlock, 0, 1);
	sem_init(&process_lock, 0, 0);
	hrt_init();
	hrt_call_every(&C, 1000, 1000, cb_C, nullptr);
	hrt_call_every(&L, 3500, 3500, cb_L, nullptr);
	pthread_t a, b, c;
	pthread_create(&a, nullptr, hrt_thread, nullptr);
	pthread_create(&b, nullptr, wq_thread, nullptr);
	pthread_create(&c, nullptr, rate_thread, nullptr);

	unsigned long last_hrt = 0, last_rate = 0, last_L = 0;
	int still_hrt = 0, still_rate = 0, still_L = 0;
	const hrt_abstime t0 = hrt_absolute_time();
	const char *verdict = "NO_FAULT";

	while (hrt_absolute_time() - t0 < duration_s * 1e6) {
		usleep(100000);
		const unsigned long h = n_hrt, r = n_rate, l = n_L;
		still_hrt = (h == last_hrt) ? still_hrt + 1 : 0;
		still_rate = (r == last_rate) ? still_rate + 1 : 0;
		still_L = (l == last_L) ? still_L + 1 : 0;
		last_hrt = h; last_rate = r; last_L = l;
		if (still_hrt >= 10 || still_rate >= 10) { verdict = "STALL"; break; }
		if (still_L >= 10) { verdict = "LOST_ENTRY"; break; }
	}

	printf("{\"variant\":\"%s\",\"verdict\":\"%s\",\"seconds\":%.2f,\"rearms\":%lu,\"hrt_ticks\":%lu,\"backup_rearms\":%lu,\"L_fires\":%lu}\n",
	       HRT_VARIANT, verdict, (hrt_absolute_time() - t0) * 1e-6, (unsigned long)n_wq, (unsigned long)n_hrt,
	       (unsigned long)n_rate, (unsigned long)n_L);
	fflush(stdout);
	_exit(0);
}
