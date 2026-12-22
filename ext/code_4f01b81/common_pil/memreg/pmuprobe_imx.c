/*
 * pmuprobe (TASK-041): per-CPU Cortex-A72 PMU counts, one line per interval. Used for calibration and, in design mb-5,
 * as the PX4 mechanism probe (cores 0-1, 1 s intervals, run on the co-runner cores in its own process group).
 * usage: pmuprobe <cpu-list e.g. 2,3> <interval_ms> <n_intervals>
 * Opens system-wide counters on each listed CPU (needs perf_event_paranoid <= 0):
 *   cycles (0x11), mem_access (0x13), l2d_cache (0x16), l2d_cache_refill (0x17), bus_access (0x19).
 * Prints: t_ms cpu cycles mem_access l2d_cache l2d_cache_refill bus_access (deltas per interval).
 */
#define _GNU_SOURCE
#include <linux/perf_event.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

static const uint64_t EV[] = {0x11, 0x13, 0x16, 0x17, 0x19};
#define NEV 5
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
static int open_ev(int type, uint64_t cfg, int cpu) {
    struct perf_event_attr a; memset(&a, 0, sizeof a);
    a.size = sizeof a; a.type = type; a.config = cfg;
    return (int)syscall(SYS_perf_event_open, &a, -1, cpu, -1, 0);
}
int main(int argc, char **argv) {
    if (argc != 4) { fprintf(stderr, "usage: pmuprobe <cpus> <interval_ms> <n>\n"); return 2; }
    int cpus[8], nc = 0; char *s = strdup(argv[1]);
    for (char *p = strtok(s, ","); p && nc < 8; p = strtok(NULL, ",")) cpus[nc++] = atoi(p);
    setvbuf(stdout, NULL, _IOLBF, 0);                       /* a line per interval survives SIGTERM */
    int iv = atoi(argv[2]), n = atoi(argv[3]), type = pmu_type();
    if (type < 0) { perror("pmu type"); return 1; }
    int fd[8][NEV]; uint64_t prev[8][NEV];
    for (int c = 0; c < nc; c++) for (int e = 0; e < NEV; e++) {
        fd[c][e] = open_ev(type, EV[e], cpus[c]);
        if (fd[c][e] < 0) { perror("perf_event_open"); return 1; }
        if (read(fd[c][e], &prev[c][e], 8) != 8) return 1;
    }
    struct timespec t0, ts; clock_gettime(CLOCK_MONOTONIC, &t0); ts = t0;
    for (int i = 1; i <= n; i++) {
        ts.tv_nsec += (long)iv * 1000000L; while (ts.tv_nsec >= 1000000000L) { ts.tv_nsec -= 1000000000L; ts.tv_sec++; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
        for (int c = 0; c < nc; c++) {
            printf("%d %d", i * iv, cpus[c]);
            for (int e = 0; e < NEV; e++) { uint64_t v; if (read(fd[c][e], &v, 8) != 8) return 1;
                printf(" %llu", (unsigned long long)(v - prev[c][e])); prev[c][e] = v; }
            printf("\n");
        }
    }
    return 0;
}
