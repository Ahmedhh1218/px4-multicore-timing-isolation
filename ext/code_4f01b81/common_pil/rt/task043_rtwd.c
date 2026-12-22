/* TASK-043 Experiment 7 (design mb-10): local starvation watchdog for PX4 runs (v3). It runs WITHOUT root, as the experiment
 * user, in every mb-10 run (OTHER and RT alike), independent of the network. The runner starts it BEFORE PX4, as
 * `prlimit --rtprio=99:99 -- ./task043_rtwd <run seconds>`; it is built per run from committed source (hashes gated).
 *
 * 1. It pins itself to CPU 2 at SCHED_FIFO 99 and arms its two SCHED_OTHER canaries (CPUs 0 and 1; explicit attributes,
 *    verified policy and CPU; bounded 1 s, else exit 5), printing {"kind":"armed"}.
 * 2. Only then does the runner start PX4. It writes ONE line to the watchdog's stdin: "<pid> <starttime> <exe path>",
 *    where starttime is field 22 of /proc/<pid>/stat. The watchdog opens a pidfd FIRST, then requires comm "px4", the
 *    exact exe path, the exact start time and the same uid (a launch token: a reused pid cannot match the start time), and
 *    prints {"kind":"target"}. No target within 30 s: exit 5.
 * 3. A canary gap > 300 ms at any time after arming trips (detection bound 320 ms). With a target: SIGSTOP via the pidfd,
 *    verify every task stopped (bounded 200 ms), demote every task to SCHED_OTHER (each must succeed), SIGKILL via the
 *    pidfd; exit 3 if all succeeded, else 4. Before the target is bound: log the stall and exit 3 (the runner, which is
 *    not confined to CPUs 0-1, then kills the whole PX4 process group).
 * 4. End: the pidfd becomes readable when PX4 (the server process, which owns every work-queue thread; PX4's -d mode does
 *    not fork) exits: exit 0 "px4_exited". Past the run bound plus 120 s: exit 0 "run_bound". Unexpected error: exit 6.
 * RT throttling (950 ms per 1 s) cannot engage before a canary on that CPU has been starved for 950 ms, so a stall trips
 * this watchdog first. CPU 2 must hold no other SCHED_FIFO/RR priority-99 task: checked by the runner before every run.
 */
#define _GNU_SOURCE
#include <dirent.h>
#include <fcntl.h>
#include <errno.h>
#include <limits.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#define STALL_MS 300
#define POLL_MS 20
#define ARM_TIMEOUT_MS 1000
#define STOP_VERIFY_MS 200
#define WD_VERSION "task043-rtwd-3.0.0"
#define TARGET_TIMEOUT_S 30.0

static _Atomic unsigned long canary_count[2];
static _Atomic int canary_policy_ok[2];

static double now_s(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec / 1e9;
}

static int pin(int cpu) {
    cpu_set_t s;
    CPU_ZERO(&s);
    CPU_SET(cpu, &s);
    return pthread_setaffinity_np(pthread_self(), sizeof s, &s);
}

static void *canary(void *arg) {
    int cpu = (int)(long)arg;
    if (pin(cpu) == 0 && sched_getscheduler(0) == SCHED_OTHER) {
        sched_yield();
        atomic_store(&canary_policy_ok[cpu], sched_getcpu() == cpu ? 1 : -1);
    } else {
        atomic_store(&canary_policy_ok[cpu], -1);
    }
    struct timespec ten = {0, 10 * 1000 * 1000};
    for (;;) {
        atomic_fetch_add(&canary_count[cpu], 1);
        nanosleep(&ten, NULL);
    }
    return NULL;
}

/* 1 if every task of pid is stopped (state T or t), 0 if not, -1 on error */
static int all_stopped(int pid) {
    char path[64];
    snprintf(path, sizeof path, "/proc/%d/task", pid);
    DIR *d = opendir(path);
    if (!d) return -1;
    int ok = 1, seen = 0;
    struct dirent *e;
    while ((e = readdir(d))) {
        if (e->d_name[0] < '0' || e->d_name[0] > '9') continue;
        char sp[320], buf[512];
        snprintf(sp, sizeof sp, "/proc/%d/task/%s/stat", pid, e->d_name);
        FILE *f = fopen(sp, "r");
        if (!f) continue;
        size_t n = fread(buf, 1, sizeof buf - 1, f);
        fclose(f);
        buf[n] = 0;
        char *rp = strrchr(buf, ')');
        if (!rp || rp[1] != ' ') { ok = -1; break; }
        seen++;
        if (rp[2] != 'T' && rp[2] != 't') ok = 0;
    }
    closedir(d);
    return seen ? ok : -1;
}

/* demote every task to SCHED_OTHER; returns the number of failures (0 = all), -1 on error */
static int demote_all(int pid, int *n_ok) {
    char path[64];
    snprintf(path, sizeof path, "/proc/%d/task", pid);
    DIR *d = opendir(path);
    if (!d) return -1;
    int fail = 0;
    *n_ok = 0;
    struct dirent *e;
    struct sched_param p = {0};
    while ((e = readdir(d))) {
        if (e->d_name[0] < '0' || e->d_name[0] > '9') continue;
        if (sched_setscheduler(atoi(e->d_name), SCHED_OTHER, &p) == 0) (*n_ok)++;
        else if (errno != ESRCH) fail++;
    }
    closedir(d);
    return fail;
}

static int parse_long(const char *s, long lo, long hi, long *out) {
    char *end;
    errno = 0;
    long v = strtol(s, &end, 10);
    if (errno || *s == 0 || *end != 0 || v < lo || v > hi) return -1;
    *out = v;
    return 0;
}

/* field 22 (starttime) of /proc/<pid>/stat; 0 on error */
static unsigned long long start_time(int pid) {
    char path[64], buf[1024];
    snprintf(path, sizeof path, "/proc/%d/stat", pid);
    FILE *f = fopen(path, "r");
    if (!f) return 0;
    size_t n = fread(buf, 1, sizeof buf - 1, f);
    fclose(f);
    buf[n] = 0;
    char *p = strrchr(buf, ')');
    if (!p) return 0;
    p += 2;                                     /* field 3 (state) */
    for (int field = 3; field < 22 && *p; field++) { p = strchr(p, ' '); if (!p) return 0; p++; }
    return strtoull(p, NULL, 10);
}

/* Bind the target from "<pid> <starttime> <exe>"; returns pidfd >= 0, or -1 (and prints why) */
static int bind_target(const char *line, int *pid_out) {
    long pidl;
    unsigned long long want_st;
    char exe_want[PATH_MAX];
    if (sscanf(line, "%ld %llu %4095s", &pidl, &want_st, exe_want) != 3 || pidl < 2 || pidl > INT_MAX) {
        fprintf(stderr, "task043_rtwd: bad target line\n");
        return -1;
    }
    int pid = (int)pidl;
    int pidfd = (int)syscall(SYS_pidfd_open, pid, 0);
    if (pidfd < 0) { perror("pidfd_open"); return -1; }
    char path[64], comm[32] = {0}, exe[PATH_MAX] = {0};
    snprintf(path, sizeof path, "/proc/%d/comm", pid);
    FILE *f = fopen(path, "r");
    if (!f || !fgets(comm, sizeof comm, f)) { if (f) fclose(f); close(pidfd); fprintf(stderr, "task043_rtwd: no process\n"); return -1; }
    fclose(f);
    comm[strcspn(comm, "\n")] = 0;
    snprintf(path, sizeof path, "/proc/%d/exe", pid);
    ssize_t el = readlink(path, exe, sizeof exe - 1);
    struct stat st;
    snprintf(path, sizeof path, "/proc/%d", pid);
    unsigned long long got_st = start_time(pid);
    if (strcmp(comm, "px4") != 0 || el <= 0 || strcmp(exe, exe_want) != 0 || got_st == 0 || got_st != want_st ||
        stat(path, &st) != 0 || st.st_uid != getuid() || syscall(SYS_pidfd_send_signal, pidfd, 0, NULL, 0) != 0) {
        fprintf(stderr, "task043_rtwd: target %d does not match its launch token\n", pid);
        close(pidfd);
        return -1;
    }
    *pid_out = pid;
    return pidfd;
}

static int trip(int c, double gap, int pid, int pidfd) {
    if (pidfd < 0) {
        printf("{\"kind\":\"stall\",\"cpu\":%d,\"gap_s\":%.6f,\"target\":null,\"complete\":false,\"t\":%.6f}\n", c, gap, now_s());
        fflush(stdout);
        return 3;
    }
    int stop_rc = (int)syscall(SYS_pidfd_send_signal, pidfd, SIGSTOP, NULL, 0);
    int stopped = 0;
    double ts = now_s();
    while (stop_rc == 0 && (now_s() - ts) * 1000.0 < STOP_VERIFY_MS) {
        if ((stopped = all_stopped(pid)) == 1) break;
        struct timespec ms = {0, 1000 * 1000};
        nanosleep(&ms, NULL);
    }
    int n_ok = 0, failed = stopped == 1 ? demote_all(pid, &n_ok) : -1;
    int kill_rc = (int)syscall(SYS_pidfd_send_signal, pidfd, SIGKILL, NULL, 0);
    int complete = stop_rc == 0 && stopped == 1 && failed == 0 && kill_rc == 0;
    printf("{\"kind\":\"stall\",\"cpu\":%d,\"gap_s\":%.6f,\"target\":%d,\"stop_rc\":%d,\"all_stopped\":%d,\"demoted\":%d,"
           "\"demote_failed\":%d,\"kill_rc\":%d,\"complete\":%s,\"t\":%.6f}\n",
           c, gap, pid, stop_rc, stopped, n_ok, failed, kill_rc, complete ? "true" : "false", now_s());
    fflush(stdout);
    return complete ? 3 : 4;
}

int main(int argc, char **argv) {
    long run_s;
    if (argc != 2 || parse_long(argv[1], 60, 900, &run_s)) {
        fprintf(stderr, "usage: task043_rtwd <run seconds 60..900>   (target line on stdin after \"armed\")\n");
        return 2;
    }
    if (pin(2) != 0) { perror("pin CPU 2"); return 5; }
    struct sched_param hp = {.sched_priority = 99};
    if (sched_setscheduler(0, SCHED_FIFO, &hp) != 0) { perror("SCHED_FIFO 99"); return 5; }
    pthread_t th[2];
    for (long c = 0; c < 2; c++) {
        pthread_attr_t a;
        struct sched_param zp = {0};
        if (pthread_attr_init(&a) || pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED) ||
            pthread_attr_setschedpolicy(&a, SCHED_OTHER) || pthread_attr_setschedparam(&a, &zp) ||
            pthread_create(&th[c], &a, canary, (void *)c)) {
            fprintf(stderr, "task043_rtwd: canary %ld not created\n", c);
            return 5;
        }
        pthread_attr_destroy(&a);
    }
    double t0 = now_s();
    for (;;) {
        int a0 = atomic_load(&canary_policy_ok[0]), a1 = atomic_load(&canary_policy_ok[1]);
        if (a0 < 0 || a1 < 0) { fprintf(stderr, "task043_rtwd: canary policy or CPU not confirmed\n"); return 5; }
        if (a0 == 1 && a1 == 1 && atomic_load(&canary_count[0]) && atomic_load(&canary_count[1])) break;
        if ((now_s() - t0) * 1000.0 > ARM_TIMEOUT_MS) { fprintf(stderr, "task043_rtwd: canaries did not arm\n"); return 5; }
        struct timespec ms = {0, 1000 * 1000};
        nanosleep(&ms, NULL);
    }
    double armed = now_s();
    printf("{\"kind\":\"armed\",\"version\":\"%s\",\"stall_ms\":%d,\"poll_ms\":%d,\"arm_s\":%.6f,\"t\":%.6f}\n",
           WD_VERSION, STALL_MS, POLL_MS, armed - t0, armed);
    fflush(stdout);
    int fl = fcntl(0, F_GETFL);
    if (fl < 0 || fcntl(0, F_SETFL, fl | O_NONBLOCK) < 0) { perror("stdin"); return 6; }
    char line[PATH_MAX + 64];
    size_t used = 0;
    int pid = -1, pidfd = -1;
    unsigned long last[2] = {atomic_load(&canary_count[0]), atomic_load(&canary_count[1])};
    double last_t[2] = {armed, armed}, max_gap[2] = {0, 0}, bound = armed + (double)run_s + 120.0;
    for (;;) {
        double t;
        if (pidfd < 0) {
            struct pollfd in = {.fd = 0, .events = POLLIN};
            int pr = poll(&in, 1, POLL_MS);
            if (pr < 0 && errno != EINTR) { perror("poll stdin"); return 6; }
            if (pr > 0) {
                ssize_t r = read(0, line + used, sizeof line - 1 - used);
                if (r > 0) used += (size_t)r;
                line[used] = 0;
                char *nl = strchr(line, '\n');
                if (nl) {
                    *nl = 0;
                    pidfd = bind_target(line, &pid);
                    if (pidfd < 0) return 5;
                    printf("{\"kind\":\"target\",\"pid\":%d,\"t\":%.6f}\n", pid, now_s());
                    fflush(stdout);
                } else if (r == 0 || used >= sizeof line - 1) {
                    fprintf(stderr, "task043_rtwd: stdin closed without a target\n");
                    return 5;
                }
            }
            if (pidfd < 0 && now_s() - armed > TARGET_TIMEOUT_S) { fprintf(stderr, "task043_rtwd: no target\n"); return 5; }
        } else {
            struct pollfd pfd = {.fd = pidfd, .events = POLLIN};
            int pr = poll(&pfd, 1, POLL_MS);
            if (pr < 0 && errno != EINTR) { perror("poll"); return 6; }
            if (pr > 0 && (pfd.revents & POLLIN)) {
                printf("{\"kind\":\"end\",\"reason\":\"px4_exited\",\"max_gap_s\":[%.6f,%.6f],\"t\":%.6f}\n",
                       max_gap[0], max_gap[1], now_s());
                return 0;
            }
        }
        t = now_s();
        for (int c = 0; c < 2; c++) {
            unsigned long v = atomic_load(&canary_count[c]);
            if (v != last[c]) { last[c] = v; last_t[c] = t; }
            double gap = t - last_t[c];
            if (gap > max_gap[c]) max_gap[c] = gap;
            if (gap * 1000.0 > STALL_MS) return trip(c, gap, pid, pidfd);
        }
        if (t > bound) {
            printf("{\"kind\":\"end\",\"reason\":\"run_bound\",\"max_gap_s\":[%.6f,%.6f],\"t\":%.6f}\n",
                   max_gap[0], max_gap[1], t);
            return 0;
        }
    }
}
