/*
 * memreg (TASK-041): user-space MemGuard-style memory-bandwidth regulator for one co-runner process group.
 *
 * Model (after Yun et al., RTAS 2013): time is divided into fixed regulation periods (default 1 ms). Each regulated
 * CPU has a budget of B PMU events (default l2d_cache_refill, 0x17: one 64-byte line fill from DRAM) per period. On each
 * regulated CPU a counter is armed to overflow after B events; when any CPU's counter overflows, the co-runner's process
 * group is stopped (SIGSTOP) until the next period boundary, where every counter is re-armed and the group is resumed
 * (SIGCONT).
 *
 * 2.x: one regulator thread per regulated CPU, pinned to that CPU (SCHED_FIFO is inherited from the process, set by
 * the supervisor). Every counter operation is therefore local to its CPU. In 1.x a single thread drove the counters of
 * both CPUs, so each of its ~16 ioctls per period was a cross-CPU call to a memory-saturated core: the regulator used
 * 22-39 % of a core and slowed the co-runner by interrupt overhead rather than by regulation (found before the freeze,
 * 2026-11-30). The accounting counter is now only read (deltas in software), never reset or re-enabled.
 *
 * Deviations from MemGuard, stated in the protocol: (1) user space, so throttling latency is a signal plus a
 * SIGSTOP rather than an interrupt handler (the overshoot per period is measured by the accounting counter); (2) the
 * throttled unit is the co-runner's process group, not the core: when one regulated core spends its budget, all of the
 * co-runner's threads and processes stop; (3) no budget reclaiming or sharing.
 *
 * usage: memreg --pid PID --cpus 2,3 --budget B [--event 0x17] [--period-us 1000] --duration-s D --out FILE
 *        memreg --selftest
 * The target must lead its own process group. Output (written after the run; no file I/O while regulating): a JSON
 * header line, then one CSV line per period:
 *   k,late_us,thr_us,r_0..r_{n-1},a_0..a_{n-1}
 * late_us: the larger boundary wake-up lateness of the regulator threads; thr_us: time stopped in the period;
 * r_c: regulating-counter events on CPU c (stops at the budget); a_c: accounting-counter events (true traffic).
 * Exit: 0 ok; 2 usage; 3 PMU/setup failure; 4 target vanished early (the run still ends with SIGCONT and the log).
 *
 * 2.5.0-imx (TASK-043 i.MX port, plan 41.23): thread-directed stop delivery. kill(-pgid, SIGSTOP) is a process-directed
 * signal; the kernel hands it to the target's main thread first when that thread is idle. mb1's main thread only sleeps
 * (20-ms nanosleeps) while its workers stream, so the group stop begins only when the main thread next gets a CPU. On
 * the board's 6.6 kernel (EEVDF) the woken main thread did not preempt the streaming worker on its CPU in time: in
 * about every second period the stop was late or overtaken by the boundary SIGCONT, and the co-runner ran unthrottled
 * (board sweep 2026-12-18; reproduced without the PMU by diag/sigstop_diag.c, where tgkill to the workers never
 * leaked). The Pi's 5.15 kernel shows no such periods, so the Pi source is unchanged. Here a low-priority scanner
 * thread lists the target's threads from /proc (every 10 ms for the first 0.5 s, then every 100 ms), and every stop
 * first sends SIGSTOP to each listed thread with tgkill (a thread-directed stop signal starts the same group stop from a
 * thread that is running), then kill(-pgid, SIGSTOP) as before for the rest of the group. Resume is unchanged
 * (SIGCONT wakes every stopped thread directly). The header adds stop_delivery, tids_seen and tid_overflow.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/perf_event.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/prctl.h>
#include <sys/syscall.h>
#include <dirent.h>
#include <time.h>
#include <unistd.h>

#define MEMREG_VERSION "memreg-2.5.0-imx"
#define MAXCPU 4

typedef struct { int32_t late_us[MAXCPU], thr_us; uint32_t cnt[MAXCPU], acc[MAXCPU]; } rec_t;

static volatile sig_atomic_t g_term;
static void on_term(int s) { (void)s; g_term = 1; }

/* shared state */
static int g_nc, g_cpus[MAXCPU], g_type, g_sig;
static pid_t g_pgid;
static uint64_t g_budget, g_ev;
static int64_t g_t0, g_period_ns, g_n;
static rec_t *g_log;
enum { RUNNING = 0, STOPPED = 1, ABORTING = 2 };      /* 2.4.0: one atomic state for stop/resume/abort (review r3, 15) */
static atomic_int g_state, g_vanished, g_quit, g_ready, g_setup_failed, g_ctl_failed;
static atomic_llong g_t0_atomic;
static atomic_llong g_thr_from, g_throttles, g_done;
static atomic_int g_bar_count, g_bar_gen;

/* 2.5.0-imx: the target's threads, for thread-directed stops (filled by the scanner; read on every stop) */
#define MAXTID 32
static atomic_int g_tids[MAXTID], g_ntid, g_tid_overflow, g_scan_quit;
static pid_t g_pid;
static void stop_group(void) {
    int n = atomic_load(&g_ntid);
    for (int i = 0; i < n; i++) syscall(SYS_tgkill, g_pid, (pid_t)atomic_load(&g_tids[i]), SIGSTOP);  /* ESRCH: gone */
    if (kill(-g_pgid, SIGSTOP)) atomic_store(&g_vanished, 1);
}
static void *scan_tids(void *arg) {
    (void)arg;
    struct sched_param sp = {0};
    pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);  /* lowering only; never competes with the regulators */
    char path[64]; snprintf(path, sizeof path, "/proc/%d/task", (int)g_pid);
    for (int i = 0; !atomic_load(&g_scan_quit); i++) {
        DIR *d = opendir(path);
        if (d) {
            struct dirent *e;
            while ((e = readdir(d))) {
                int t = atoi(e->d_name), n = atomic_load(&g_ntid), known = 0;
                if (t <= 0) continue;
                for (int j = 0; j < n; j++) if (atomic_load(&g_tids[j]) == t) { known = 1; break; }
                if (known) continue;
                if (n == MAXTID) { atomic_store(&g_tid_overflow, 1); continue; }
                atomic_store(&g_tids[n], t); atomic_store(&g_ntid, n + 1);  /* single writer: publish after the slot */
            }
            closedir(d);
        }
        struct timespec w = {0, i < 50 ? 10000000 : 100000000}; nanosleep(&w, NULL);
    }
    return NULL;
}

static int64_t mono_ns(void) {
    struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000000000LL + t.tv_nsec;
}
static struct timespec to_ts(int64_t ns) { struct timespec t = {ns / 1000000000LL, ns % 1000000000LL}; return t; }

/* TASK-043 i.MX port: the Pi 4's Cortex-A72 PMU first (unchanged behaviour there), else the i.MX 8M Plus's Cortex-A53
 * PMU. The raw events used are ARMv8 common events with the same numbers on both cores. */
static int pmu_type(void) {
    static const char *dev[] = {"/sys/bus/event_source/devices/armv8_cortex_a72/type",
                                "/sys/bus/event_source/devices/armv8_cortex_a53/type"};
    for (unsigned i = 0; i < sizeof dev / sizeof dev[0]; i++) {
        FILE *f = fopen(dev[i], "r");
        int t = -1; if (f) { if (fscanf(f, "%d", &t) != 1) t = -1; fclose(f); }
        if (t >= 0) return t;
    }
    return -1;
}

static int open_counter(uint64_t ev, int cpu, uint64_t budget, pid_t owner_tid) {
    struct perf_event_attr a; memset(&a, 0, sizeof a);
    a.size = sizeof a; a.type = (uint32_t)g_type; a.config = ev;
    a.sample_period = budget; a.disabled = 1; a.wakeup_events = 1;
    int fd = (int)syscall(SYS_perf_event_open, &a, -1, cpu, -1, 0);
    if (fd < 0) return -1;
    if (!budget) return fd;                                  /* plain accounting counter: no signal */
    struct f_owner_ex own = {F_OWNER_TID, owner_tid};
    if (fcntl(fd, F_SETOWN_EX, &own) || fcntl(fd, F_SETSIG, g_sig) ||
        fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_ASYNC)) { close(fd); return -1; }
    return fd;
}

static uint64_t rd(int fd) {
    uint64_t v = 0;
    if (read(fd, &v, sizeof v) != sizeof v) { atomic_store(&g_ctl_failed, 1); atomic_store(&g_quit, 1); v = 0; }
    return v;
}
/* 2.2.0: every counter control is checked; a failure ends regulation at once (exit 3, logged in the header), so a run can
   never continue with a counter left disabled or armed at a stale budget (independent review r1, finding 2). */
static void ctl(int fd, unsigned long req, unsigned long arg) {
    if (ioctl(fd, req, arg) != 0) { atomic_store(&g_ctl_failed, 1); atomic_store(&g_quit, 1); }
}

/* Two-phase boundary protocol (2.3.0; independent review r2, finding 17). Generation-counting spin barrier: each thread
   runs on its own CPU at SCHED_FIFO, so the wait is only the skew between the threads' boundary work. A thread that
   waits longer than BARRIER_TIMEOUT_NS ends the process fail-closed: it resumes the co-runner's group and exits 3, so a
   run can never continue with half-armed counters or a stalled regulator. */
#define BARRIER_TIMEOUT_NS 50000000LL
static void barrier_wait(void) {
    int gen = atomic_load(&g_bar_gen);
    if (atomic_fetch_add(&g_bar_count, 1) == g_nc - 1) {
        atomic_store(&g_bar_count, 0);
        atomic_fetch_add(&g_bar_gen, 1);
        return;
    }
    int64_t deadline = mono_ns() + BARRIER_TIMEOUT_NS;
    while (atomic_load(&g_bar_gen) == gen) {
        if (mono_ns() > deadline) {
            /* ABORTING first: no thread can start a new stop afterwards, and a stop already in flight is undone by its
               own thread's re-check (below) and by the second SIGCONT here. */
            atomic_store(&g_state, ABORTING);
            kill(-g_pgid, SIGCONT);
            struct timespec five = {0, 5000000}; nanosleep(&five, NULL);
            kill(-g_pgid, SIGCONT);
            fprintf(stderr, "memreg: boundary barrier timed out; regulation aborted\n");
            _exit(3);
        }
    }
}

static void *regulate(void *arg) {
    int c = (int)(intptr_t)arg;
    cpu_set_t cs; CPU_ZERO(&cs); CPU_SET(g_cpus[c], &cs);
    pid_t tid = (pid_t)syscall(SYS_gettid);
    int fd = -1, fa = -1;
    if (sched_setaffinity(0, sizeof cs, &cs) ||
        (fd = open_counter(g_ev, g_cpus[c], g_budget, tid)) < 0 || (fa = open_counter(g_ev, g_cpus[c], 0, tid)) < 0) {
        atomic_store(&g_setup_failed, 1);
    }
    sigset_t set; sigemptyset(&set); sigaddset(&set, g_sig);
    /* Startup (2.4.0; review r3, finding 16): each thread first pins itself and opens its counters; only when every
       thread is ready does main choose t0 (2 ms ahead) and release them. Counters are armed at release, so period 0
       is the first period that is actually regulated and the logged t0 is its true start. */
    atomic_fetch_add(&g_ready, 1);
    /* Sleep-poll, never spin: the threads run at SCHED_FIFO on the same CPUs as main, which must run to choose t0
       (a spin here deadlocked main in the 2.4.0 development build). */
    while (atomic_load(&g_t0_atomic) == 0) { struct timespec p50 = {0, 50000}; nanosleep(&p50, NULL); }
    if (atomic_load(&g_setup_failed)) { if (fd >= 0) close(fd); if (fa >= 0) close(fa); return NULL; }
    { struct timespec t = to_ts(g_t0); clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t, NULL); }
    ctl(fd, PERF_EVENT_IOC_RESET, 0); ctl(fd, PERF_EVENT_IOC_PERIOD, (unsigned long)&g_budget); ctl(fd, PERF_EVENT_IOC_REFRESH, 1);
    ctl(fa, PERF_EVENT_IOC_RESET, 0); ctl(fa, PERF_EVENT_IOC_ENABLE, 0);
    uint64_t prev_acc = 0;
    for (int64_t k = 0; k < g_n; k++) {
        int64_t end = g_t0 + (k + 1) * g_period_ns;
        for (;;) {                                           /* this CPU's overflow, or the period boundary */
            int64_t now = mono_ns(); if (now >= end) break;
            struct timespec rel = to_ts(end - now); siginfo_t si;
            int s = sigtimedwait(&set, &si, &rel);
            if (s == g_sig) {
                int was = RUNNING;
                if (atomic_compare_exchange_strong(&g_state, &was, STOPPED)) {
                    atomic_store(&g_thr_from, mono_ns());
                    atomic_fetch_add(&g_throttles, 1);
                    stop_group();
                    if (atomic_load(&g_state) == ABORTING) kill(-g_pgid, SIGCONT);  /* an abort raced this stop */
                }
            } else if (s < 0 && errno != EAGAIN && errno != EINTR) break;
        }
        int64_t late = mono_ns() - end;
        g_log[k].late_us[c] = (int32_t)(late / 1000);
        /* Local accounting and re-arm. A regulating counter that reached its budget has overflowed: the kernel disabled
           it and used up its event limit, so it is re-armed with REFRESH(1); one that did not overflow still holds its
           limit and is only re-enabled (refreshing it would raise the limit and delay its next signal; dev calibration
           2026-11-29). PERIOD clears the overflow countdown left from this period. */
        ctl(fd, PERF_EVENT_IOC_DISABLE, 0);
        uint64_t v = rd(fd), w = rd(fa);
        g_log[k].cnt[c] = (uint32_t)(v > UINT32_MAX ? UINT32_MAX : v);
        g_log[k].acc[c] = (uint32_t)(w - prev_acc > UINT32_MAX ? UINT32_MAX : w - prev_acc);
        prev_acc = w;
        { siginfo_t si; struct timespec z = {0, 0}; while (sigtimedwait(&set, &si, &z) == g_sig) {} }  /* drop stale */
        ctl(fd, PERF_EVENT_IOC_RESET, 0);
        ctl(fd, PERF_EVENT_IOC_PERIOD, (unsigned long)&g_budget);
        if (v >= g_budget) ctl(fd, PERF_EVENT_IOC_REFRESH, 1); else ctl(fd, PERF_EVENT_IOC_ENABLE, 0);
        /* Phase 1 done on every CPU (disable, read, drain, re-arm). Only then does the leader resume the group, so a
           stop raised by any CPU in this period is always seen, and no CPU is still re-arming when the group runs. */
        barrier_wait();
        if (c == 0) {
            int was = STOPPED;
            if (atomic_compare_exchange_strong(&g_state, &was, RUNNING)) {
                g_log[k].thr_us = (int32_t)((mono_ns() - atomic_load(&g_thr_from)) / 1000);
                if (kill(-g_pgid, SIGCONT)) atomic_store(&g_vanished, 1);
            }
            atomic_store(&g_done, k + 1);
            if (g_term || atomic_load(&g_vanished) || atomic_load(&g_ctl_failed)) atomic_store(&g_quit, 1);
        }
        barrier_wait();                                      /* phase 2: every CPU leaves with the same quit decision */
        if (atomic_load(&g_quit)) break;
    }
    close(fd); close(fa);
    return NULL;
}

static int selftest(void) {
    int64_t a = mono_ns(); struct timespec t = to_ts(a + 1000000);
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t, NULL);
    int ok = mono_ns() - a >= 1000000 && pmu_type() >= 0;
    printf("SELFTEST %s %s\n", MEMREG_VERSION, ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}

int main(int argc, char **argv) {
    pid_t pid = 0; int period_us = 1000, duration_s = 0;
    const char *out = NULL;
    g_ev = 0x17;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--selftest")) return selftest();
        else if (!strcmp(argv[i], "--pid") && i + 1 < argc) pid = (pid_t)atoi(argv[++i]);
        else if (!strcmp(argv[i], "--budget") && i + 1 < argc) g_budget = strtoull(argv[++i], NULL, 0);
        else if (!strcmp(argv[i], "--event") && i + 1 < argc) g_ev = strtoull(argv[++i], NULL, 0);
        else if (!strcmp(argv[i], "--period-us") && i + 1 < argc) period_us = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--duration-s") && i + 1 < argc) duration_s = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--out") && i + 1 < argc) out = argv[++i];
        else if (!strcmp(argv[i], "--cpus") && i + 1 < argc) {
            char *s = strdup(argv[++i]);
            for (char *p = strtok(s, ","); p; p = strtok(NULL, ",")) { if (g_nc == MAXCPU) return 2; g_cpus[g_nc++] = atoi(p); }
            free(s);
        } else { fprintf(stderr, "memreg: bad argument %s\n", argv[i]); return 2; }
    }
    if (pid <= 1 || g_nc < 1 || g_budget < 1 || period_us < 100 || period_us > 100000 || duration_s < 1 ||
        duration_s > 3600 || !out) {
        fprintf(stderr, "usage: memreg --pid PID --cpus 2,3 --budget B [--event 0x17] [--period-us 1000] "
                        "--duration-s D --out FILE\n");
        return 2;
    }
    if ((g_type = pmu_type()) < 0) { fprintf(stderr, "memreg: no A72 PMU\n"); return 3; }
    g_pgid = getpgid(pid);
    if (g_pgid != pid) { fprintf(stderr, "memreg: target %d does not lead its process group (pgid %d)\n", (int)pid, (int)g_pgid); return 3; }
    g_pid = pid;
    g_sig = SIGRTMIN + 1;
    sigset_t set; sigemptyset(&set); sigaddset(&set, g_sig);
    pthread_sigmask(SIG_BLOCK, &set, NULL);                 /* inherited: overflow signals are taken synchronously */
    struct sigaction sa; memset(&sa, 0, sizeof sa); sa.sa_handler = on_term;
    sigaction(SIGTERM, &sa, NULL); sigaction(SIGINT, &sa, NULL);
    prctl(PR_SET_TIMERSLACK, 1UL);

    /* The supervisor raises this process to SCHED_FIFO through task041-rt, which changes the main thread only. The
       regulator threads must inherit that policy, so they are created only once it is observed (at most 5 s). */
    for (int i = 0; sched_getscheduler(0) != SCHED_FIFO; i++) {
        if (i >= 500) { fprintf(stderr, "memreg: not SCHED_FIFO after 5 s; refusing to regulate at normal priority\n"); return 3; }
        struct timespec ten = {0, 10000000}; nanosleep(&ten, NULL);
    }
    g_period_ns = (int64_t)period_us * 1000;
    g_n = (int64_t)duration_s * 1000000LL / period_us;
    g_log = calloc((size_t)g_n, sizeof *g_log); if (!g_log) return 3;
    pthread_t th[MAXCPU];
    for (int c = 0; c < g_nc; c++)
        if (pthread_create(&th[c], NULL, regulate, (void *)(intptr_t)c)) { atomic_store(&g_setup_failed, 1); return 3; }
    int64_t ready_deadline = mono_ns() + 2000000000LL;
    while (atomic_load(&g_ready) < g_nc) {                   /* every thread pinned, counters opened */
        if (mono_ns() > ready_deadline) { atomic_store(&g_setup_failed, 1); break; }
        struct timespec us = {0, 100000}; nanosleep(&us, NULL);
    }
    pthread_t scanner; int scanning = !pthread_create(&scanner, NULL, scan_tids, NULL);
    if (!scanning) atomic_store(&g_setup_failed, 1);
    g_t0 = mono_ns() + 2000000;                              /* chosen only now: the first period really is period 0 */
    atomic_store(&g_t0_atomic, g_t0);
    for (int c = 0; c < g_nc; c++) pthread_join(th[c], NULL);
    atomic_store(&g_scan_quit, 1);
    if (scanning) pthread_join(scanner, NULL);
    atomic_store(&g_state, ABORTING);                        /* no stop after this point */
    kill(-g_pgid, SIGCONT);                                  /* unconditional: the group never ends stopped */
    if (atomic_load(&g_setup_failed)) { perror("memreg: setup (affinity or perf_event_open)"); kill(-g_pgid, SIGCONT); return 3; }

    int64_t k = atomic_load(&g_done);
    FILE *f = fopen(out, "w"); if (!f) { perror("memreg: out"); return 3; }
    fprintf(f, "{\"version\":\"%s\",\"pid\":%d,\"event\":%llu,\"budget\":%llu,\"period_us\":%d,\"t0_monotonic_ns\":%lld,\"cpus\":[",
            MEMREG_VERSION, (int)pid, (unsigned long long)g_ev, (unsigned long long)g_budget, period_us, (long long)g_t0);
    for (int c = 0; c < g_nc; c++) fprintf(f, "%s%d", c ? "," : "", g_cpus[c]);
    int32_t max_late = 0;
    for (int64_t i = 0; i < k; i++) for (int c = 0; c < g_nc; c++) if (g_log[i].late_us[c] > max_late) max_late = g_log[i].late_us[c];
    fprintf(f, "],\"periods_planned\":%lld,\"periods_done\":%lld,\"throttled_periods\":%lld,\"max_late_us\":%d,"
               "\"vanished\":%s,\"counter_control_failed\":%s,\"stop_delivery\":\"tgkill-threads+group\","
               "\"tids_seen\":%d,\"tid_overflow\":%s}\n", (long long)g_n, (long long)k,
            (long long)atomic_load(&g_throttles), max_late, atomic_load(&g_vanished) ? "true" : "false",
            atomic_load(&g_ctl_failed) ? "true" : "false", atomic_load(&g_ntid),
            atomic_load(&g_tid_overflow) ? "true" : "false");
    for (int64_t i = 0; i < k; i++) {
        int32_t lt = 0; for (int c = 0; c < g_nc; c++) if (g_log[i].late_us[c] > lt) lt = g_log[i].late_us[c];
        fprintf(f, "%lld,%d,%d", (long long)i, lt, g_log[i].thr_us);
        for (int c = 0; c < g_nc; c++) fprintf(f, ",%u", g_log[i].cnt[c]);
        for (int c = 0; c < g_nc; c++) fprintf(f, ",%u", g_log[i].acc[c]);
        fputc('\n', f);
    }
    fclose(f);
    return atomic_load(&g_ctl_failed) ? 3 : atomic_load(&g_vanished) ? 4 : 0;
}
