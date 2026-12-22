/* TASK-043 Experiment 6: calibration of the true kernel stop-entry and resume latency of SIGSTOP/SIGCONT on the Pi
 * (the /proc observer used for safety verification is ~5 ms per snapshot, so it cannot resolve these).
 *
 * A child process runs NT threads pinned to CPUs 0-1: one busy thread per CPU that stores CLOCK_MONOTONIC continuously,
 * and sleeper threads that wake every 1 ms (the PX4-like case). The parent, pinned to CPU 2, sends SIGSTOP via a pidfd,
 * waits until the commanded length, sends SIGCONT, and afterwards reads the busy threads' shared timestamps:
 *   stop_entry_us = last busy timestamp before the stop - SIGSTOP send time   (<= 0 means it stopped before the send
 *                   returned; reported as is)
 *   resume_us     = first busy timestamp after the stop - SIGCONT send time
 * Output: an identity line (kernel release, CPU 0-2 frequencies), then one JSON line per pulse. Fail-closed (plan
 * section 14 item 7): every affinity, pidfd and signal call is checked, the parent waits for a child-ready barrier (all
 * threads pinned and sampling), and a pulse with a missing or overwritten busy sample exits non-zero.
 * Usage: sig_latency <pulse_ms> <pulses>
 */
#define _GNU_SOURCE
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/utsname.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define NBUSY 2
#define NSLEEP 14
#define RING 4096

struct shared {
    _Atomic long long ring[NBUSY][RING]; /* ns timestamps */
    _Atomic unsigned idx[NBUSY];
    _Atomic int ready;   /* threads pinned (busy and sleepers) */
    _Atomic int failed;  /* a child thread could not pin itself */
};
static struct shared *sh;

static long long now_ns(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000000LL + t.tv_nsec;
}

static void pin(int cpu) {
    cpu_set_t s;
    CPU_ZERO(&s);
    CPU_SET(cpu, &s);
    if (pthread_setaffinity_np(pthread_self(), sizeof s, &s) != 0) atomic_store(&sh->failed, 1);
    atomic_fetch_add(&sh->ready, 1);
}

static void die(const char *what) {
    perror(what);
    exit(1);
}

static void freq(int cpu, char *out, size_t n) {
    char path[96];
    snprintf(path, sizeof path, "/sys/devices/system/cpu/cpu%d/cpufreq/scaling_cur_freq", cpu);
    FILE *f = fopen(path, "r");
    if (!f || !fgets(out, (int)n, f)) snprintf(out, n, "null");
    if (f) fclose(f);
    out[strcspn(out, "\n")] = 0;
}

static void *busy(void *arg) {
    int k = (int)(long)arg;
    pin(k);
    for (;;) {
        long long t = now_ns();
        unsigned i = atomic_load(&sh->idx[k]);
        atomic_store(&sh->ring[k][i % RING], t);
        atomic_store(&sh->idx[k], i + 1);
        /* a sample every ~20 us keeps the ring covering ~80 ms */
        long long until = t + 20000;
        while (now_ns() < until) {}
    }
    return NULL;
}

static void *sleeper(void *arg) {
    pin((int)(long)arg % 2);
    struct timespec d = {0, 1000000};
    for (;;) nanosleep(&d, NULL);
    return NULL;
}

int main(int argc, char **argv) {
    if (argc != 3) { fprintf(stderr, "usage: sig_latency <pulse_ms> <pulses>\n"); return 2; }
    int pulse_ms = atoi(argv[1]), pulses = atoi(argv[2]);
    sh = mmap(NULL, sizeof *sh, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    if (sh == MAP_FAILED) { perror("mmap"); return 1; }
    if (pulse_ms < 1 || pulse_ms > 200 || pulses < 1) { fprintf(stderr, "bad arguments\n"); return 2; }
    cpu_set_t s;
    CPU_ZERO(&s);
    CPU_SET(2, &s);
    if (sched_setaffinity(0, sizeof s, &s) != 0) die("sched_setaffinity CPU 2");
    pid_t child = fork();
    if (child < 0) die("fork");
    if (child == 0) {
        pthread_t t;
        for (long i = 0; i < NBUSY; i++)
            if (pthread_create(&t, NULL, busy, (void *)i) != 0) atomic_store(&sh->failed, 1);
        for (long i = 0; i < NSLEEP; i++)
            if (pthread_create(&t, NULL, sleeper, (void *)i) != 0) atomic_store(&sh->failed, 1);
        for (;;) pause();
    }
    int fd = (int)syscall(SYS_pidfd_open, child, 0);
    if (fd < 0) { perror("pidfd_open"); kill(child, SIGKILL); return 1; }
    for (int i = 0; atomic_load(&sh->ready) < NBUSY + NSLEEP; i++) {  /* child-ready barrier */
        if (atomic_load(&sh->failed) || i > 5000) { fprintf(stderr, "child threads not ready\n"); kill(child, SIGKILL); return 1; }
        usleep(1000);
    }
    if (atomic_load(&sh->failed)) { fprintf(stderr, "child thread setup failed\n"); kill(child, SIGKILL); return 1; }
    usleep(200000);
    struct utsname u;
    uname(&u);
    char f0[32], f1[32], f2[32];
    freq(0, f0, sizeof f0);
    freq(1, f1, sizeof f1);
    freq(2, f2, sizeof f2);
    printf("{\"kind\":\"identity\",\"probe\":\"sig_latency\",\"kernel_release\":\"%s\",\"cpu_khz\":[%s,%s,%s],"
           "\"pulse_ms\":%d,\"pulses\":%d,\"busy_threads\":%d,\"sleeper_threads\":%d}\n",
           u.release, f0, f1, f2, pulse_ms, pulses, NBUSY, NSLEEP);
    for (int p = 0; p < pulses; p++) {
        unsigned before[NBUSY];
        for (int k = 0; k < NBUSY; k++) before[k] = atomic_load(&sh->idx[k]);
        long long t_stop = now_ns();
        if (syscall(SYS_pidfd_send_signal, fd, SIGSTOP, NULL, 0) != 0) { perror("SIGSTOP"); kill(child, SIGKILL); return 1; }
        while (now_ns() < t_stop + pulse_ms * 1000000LL) {}
        long long t_cont = now_ns();
        if (syscall(SYS_pidfd_send_signal, fd, SIGCONT, NULL, 0) != 0) { perror("SIGCONT"); kill(child, SIGKILL); return 1; }
        usleep(30000);
        double stop_us[NBUSY], resume_us[NBUSY];
        for (int k = 0; k < NBUSY; k++) {
            unsigned end = atomic_load(&sh->idx[k]);
            if (end - before[k] + 1 >= RING) { fprintf(stderr, "pulse %d: ring overwritten\n", p); kill(child, SIGKILL); return 3; }
            long long last_before = 0, first_after = 0;
            /* start one sample before the snapshot (amendment, plan section 36): with a sample every ~20 us and a
               ~15 us stop entry, often no sample is written between the snapshot and the stop, and the last sample
               before the stop is then the one just before the snapshot; the 1 ms freshness check below still holds */
            for (unsigned i = before[k] ? before[k] - 1 : 0; i < end; i++) {
                long long v = atomic_load(&sh->ring[k][i % RING]);
                if (v <= t_cont) last_before = v;
                else if (!first_after) first_after = v;
            }
            /* the busy thread must have sampled after the send of SIGSTOP was prepared, and after the resume */
            if (!last_before || last_before < t_stop - 1000000LL || !first_after) {
                fprintf(stderr, "pulse %d cpu %d: missing sample\n", p, k);
                kill(child, SIGKILL);
                return 3;
            }
            stop_us[k] = (last_before - t_stop) / 1e3;
            resume_us[k] = (first_after - t_cont) / 1e3;
        }
        printf("{\"pulse\":%d,\"pulse_ms\":%d", p, pulse_ms);
        for (int k = 0; k < NBUSY; k++)
            printf(",\"cpu%d_stop_entry_us\":%.1f,\"cpu%d_resume_us\":%.1f", k, stop_us[k], k, resume_us[k]);
        printf("}\n");
        fflush(stdout);
        usleep(200000);
    }
    kill(child, SIGKILL);
    waitpid(child, NULL, 0);
    return 0;
}
