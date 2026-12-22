/*
 * mgcount (TASK-043 Experiment 10, design mb-11, plan 49.5, 49.9 and 49.13): per-CPU L2D_CACHE_REFILL (ARM event 0x17)
 * counts in two counting domains on the co-runner CPUs, sampled on CLOCK_MONOTONIC once per interval, cumulative since
 * open.
 *   user  : exclude_kernel = 1, exclude_hv = 1  (MemGuard's own counting domain: memguard-basic.c sets exclude_kernel)
 *   all   : no exclude bits                       (memreg's counting domain: memreg.c open_counter sets none)
 * Each event is opened system-wide on one CPU (pid -1, cpu c; needs perf_event_paranoid <= 0) with
 * PERF_FORMAT_TOTAL_TIME_ENABLED | PERF_FORMAT_TOTAL_TIME_RUNNING, so multiplexing is visible: a sample whose
 * time_running differs from time_enabled was multiplexed and the host gate rejects the run.
 *
 * Plan 49.13 (per-CPU workers): every perf operation on CPU c's events (open, read, close) is made by a worker thread
 * pinned to CPU c. memreg also opens system-wide events on CPUs 2-3, so both share each CPU's perf context mutex. The
 * single-threaded 49.9 version read CPU 2's events while running on CPU 3; preempted there by memreg's SCHED_FIFO
 * thread spinning at its boundary barrier, it held CPU 2's mutex while memreg's CPU-2 thread waited for it in an ioctl,
 * and memreg's 50 ms barrier timed out (exit 3; Exp 10 pilot try 2). With per-CPU workers the holder of CPU c's mutex
 * always runs on CPU c, where the only FIFO thread is memreg's own CPU-c thread, which sleeps while it waits for that
 * mutex, so the holder runs and releases it.
 * The main thread only schedules the samples (absolute CLOCK_MONOTONIC ticks) and prints; the output format is
 * unchanged from 49.9.
 * usage: mgcount <cpu-list e.g. 2,3> <interval_ms> <n_intervals>
 * Output (line-buffered, so every line written before SIGTERM survives):
 *   MGCOUNT 1 <cpu-list> <interval_ms>
 *   T0 <t0_monotonic_ns>
 *   S <i> <t_monotonic_ns> <cpu> <user_count> <user_enabled_ns> <user_running_ns> <all_count> <all_enabled_ns> <all_running_ns>
 *   END <n_samples>                      (only on a normal end or SIGTERM/SIGINT)
 */
#define _GNU_SOURCE
#include <errno.h>
#include <linux/perf_event.h>
#include <pthread.h>
#include <sched.h>
#include <semaphore.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#define MAXC 8
static volatile sig_atomic_t stop_flag = 0;
static void on_sig(int s) { (void)s; stop_flag = 1; }

enum { CMD_READ = 1, CMD_QUIT = 2 };
struct worker {
    pthread_t th;
    int cpu, type, fd[2], err;        /* err: 1 setup failed, 2 read failed */
    int cmd;
    uint64_t u[3], a[3];
    sem_t go, done;
};

static int pmu_type(void) {
    FILE *f = fopen("/sys/bus/event_source/devices/armv8_cortex_a53/type", "r");
    int t = -1; if (f) { if (fscanf(f, "%d", &t) != 1) t = -1; fclose(f); } return t;
}
static int open_ev(int type, int cpu, int user_only) {
    struct perf_event_attr a; memset(&a, 0, sizeof a);
    a.size = sizeof a; a.type = (uint32_t)type; a.config = 0x17;
    a.read_format = PERF_FORMAT_TOTAL_TIME_ENABLED | PERF_FORMAT_TOTAL_TIME_RUNNING;
    if (user_only) { a.exclude_kernel = 1; a.exclude_hv = 1; }
    return (int)syscall(SYS_perf_event_open, &a, -1, cpu, -1, 0);
}
static int rd(int fd, uint64_t v[3]) { return read(fd, v, 3 * sizeof(uint64_t)) == (ssize_t)(3 * sizeof(uint64_t)) ? 0 : -1; }
static uint64_t now_ns(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint64_t)t.tv_sec * 1000000000ULL + (uint64_t)t.tv_nsec; }

/* Retry only an interrupted wait; any other semaphore error is fatal (never an endless loop). */
static void wait_sem(sem_t *s) {
    while (sem_wait(s) != 0) if (errno != EINTR) { perror("sem_wait"); _exit(1); }
}

static void *work(void *arg) {
    struct worker *w = arg;
    cpu_set_t cs; CPU_ZERO(&cs); CPU_SET(w->cpu, &cs);
    w->fd[0] = w->fd[1] = -1;
    if (sched_setaffinity(0, sizeof cs, &cs) || sched_getcpu() != w->cpu ||
        (w->fd[0] = open_ev(w->type, w->cpu, 1)) < 0 || (w->fd[1] = open_ev(w->type, w->cpu, 0)) < 0)
        w->err = 1;
    if (sem_post(&w->done)) { perror("sem_post"); _exit(1); }  /* setup reported */
    for (;;) {
        wait_sem(&w->go);
        if (w->cmd == CMD_QUIT) break;
        if (!w->err && (rd(w->fd[0], w->u) || rd(w->fd[1], w->a))) w->err = 2;
        if (sem_post(&w->done)) { perror("sem_post"); _exit(1); }
    }
    if (w->fd[0] >= 0) close(w->fd[0]);
    if (w->fd[1] >= 0) close(w->fd[1]);
    return NULL;
}

static void quit_all(struct worker *w, int nc) {
    for (int c = 0; c < nc; c++) { w[c].cmd = CMD_QUIT; if (sem_post(&w[c].go)) { perror("sem_post"); _exit(1); } }
    for (int c = 0; c < nc; c++) pthread_join(w[c].th, NULL);
}

int main(int argc, char **argv) {
    if (argc != 4) { fprintf(stderr, "usage: mgcount <cpus> <interval_ms> <n>\n"); return 2; }
    int cpus[MAXC], nc = 0; char *s = strdup(argv[1]);
    for (char *p = strtok(s, ","); p; p = strtok(NULL, ",")) {
        if (nc == MAXC) { fprintf(stderr, "more than %d cpus\n", MAXC); return 2; }
        char *end; long c = strtol(p, &end, 10);
        if (*end || c < 0 || c > 63) { fprintf(stderr, "bad cpu %s\n", p); return 2; }
        cpus[nc++] = (int)c;
    }
    long iv = strtol(argv[2], NULL, 10), n = strtol(argv[3], NULL, 10);
    if (nc < 1 || iv < 10 || iv > 10000 || n < 1 || n > 100000) { fprintf(stderr, "bad arguments\n"); return 2; }
    setvbuf(stdout, NULL, _IOLBF, 0);
    /* The handlers are installed before anything else, so a SIGTERM at any point sets stop_flag and the run still ends
       with END. Signals go to the main thread only: the workers are created with every signal blocked and keep that
       mask; the main thread restores its own mask after creating them. */
    struct sigaction sa; memset(&sa, 0, sizeof sa); sa.sa_handler = on_sig;
    if (sigaction(SIGTERM, &sa, NULL) || sigaction(SIGINT, &sa, NULL)) { perror("sigaction"); return 1; }
    sigset_t all, old; sigfillset(&all);
    if (pthread_sigmask(SIG_BLOCK, &all, &old)) { fprintf(stderr, "pthread_sigmask failed\n"); return 1; }
    int type = pmu_type();
    if (type < 0) { perror("pmu type"); return 1; }
    static struct worker w[MAXC];
    int started = 0;
    for (int c = 0; c < nc; c++) {
        memset(&w[c], 0, sizeof w[c]);
        w[c].cpu = cpus[c]; w[c].type = type;
        if (sem_init(&w[c].go, 0, 0) || sem_init(&w[c].done, 0, 0)) { perror("sem_init"); quit_all(w, started); return 1; }
        if (pthread_create(&w[c].th, NULL, work, &w[c]) != 0) { fprintf(stderr, "pthread_create failed\n"); quit_all(w, started); return 1; }
        started++;
    }
    if (pthread_sigmask(SIG_SETMASK, &old, NULL)) { fprintf(stderr, "pthread_sigmask failed\n"); quit_all(w, nc); return 1; }
    for (int c = 0; c < nc; c++) {
        wait_sem(&w[c].done);
        if (w[c].err) { fprintf(stderr, "perf_event_open on CPU %d failed\n", w[c].cpu); quit_all(w, nc); return 1; }
    }
    printf("MGCOUNT 1 %s %ld\n", argv[1], iv);
    uint64_t t0 = now_ns();
    printf("T0 %llu\n", (unsigned long long)t0);
    struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
    long i;
    for (i = 1; i <= n && !stop_flag; i++) {
        ts.tv_nsec += iv * 1000000L; while (ts.tv_nsec >= 1000000000L) { ts.tv_nsec -= 1000000000L; ts.tv_sec++; }
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) != 0 && !stop_flag) { }
        uint64_t t = now_ns();
        for (int c = 0; c < nc; c++) { w[c].cmd = CMD_READ; if (sem_post(&w[c].go)) { perror("sem_post"); _exit(1); } }
        for (int c = 0; c < nc; c++) wait_sem(&w[c].done);
        for (int c = 0; c < nc; c++) if (w[c].err) { fprintf(stderr, "read on CPU %d failed\n", w[c].cpu); quit_all(w, nc); return 1; }
        for (int c = 0; c < nc; c++)
            printf("S %ld %llu %d %llu %llu %llu %llu %llu %llu\n", i, (unsigned long long)t, cpus[c],
                   (unsigned long long)w[c].u[0], (unsigned long long)w[c].u[1], (unsigned long long)w[c].u[2],
                   (unsigned long long)w[c].a[0], (unsigned long long)w[c].a[1], (unsigned long long)w[c].a[2]);
    }
    printf("END %ld\n", i - 1);
    quit_all(w, nc);
    return 0;
}
