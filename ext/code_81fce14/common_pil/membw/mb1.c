/*
 * MB1 -- versioned memory-bandwidth co-runner and CPU-demand-matched control (TASK-034, spec mb-spec-1).
 *
 * Both modes run the *same* integer STREAM-triad kernel, a[i] = b[i] + K*c[i] (uint32, wrapping), on
 * T threads that stay busy (100 % duty) for the whole run. They differ only in footprint:
 *   bw  : 3 arrays of 32 MiB per thread (96 MiB, far above the Pi 4's shared 1 MiB L2): every unit streams from DRAM
 *   cpu : 3 arrays of 4 KiB per thread (12 KiB, inside the 32 KiB L1d): the same instruction stream and the same
 *         number of elements per unit, but no shared-cache or DRAM traffic
 * so CPU demand (thread CPU time) is matched by construction and the memory-system pressure is the manipulated factor.
 * The Pi 4B exposes no unprivileged PMU (perf_event_paranoid=4), so DRAM traffic is not counted by hardware here:
 * "bw generates DRAM traffic" is established by footprint design plus the victim `probe` (see protocol), not by counters.
 *
 * Inputs are pure functions of (thread, index). The triad is idempotent, so the final arrays do not depend on how many
 * passes ran and the final per-thread checksums can be recomputed independently (reference.py). Per-second unit counts
 * and per-thread CPU time are kept in memory and written after the run (no file I/O while measuring).
 * `probe` is a deterministic pointer-chase victim used only for calibration on an otherwise idle Pi.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>

#define MB1_VERSION "mb-1.0.0"
#define MB1_ARRAY_ELEMS_BW 8388608
#define MB1_ARRAY_ELEMS_CPU 1024
#define MB1_UNIT_ELEMS 1048576
#define MB1_MULT_K 3
#define MB1_SEED 0x4D42B001u
#define MB1_MAX_THREADS 8
#define MB1_MAX_DURATION_S 3600
#define MB1_START_DELAY_NS 100000000LL
#define MB1_PROBE_L2_BYTES 524288
#define MB1_PROBE_DRAM_BYTES 67108864
#define MB1_PROBE_NODE_BYTES 64

static inline uint32_t mix32(uint32_t x) {
    x ^= x >> 16; x *= 0x7feb352dU; x ^= x >> 15; x *= 0x846ca68bU; x ^= x >> 16;
    return x;
}
static inline uint32_t thread_seed(uint32_t t) { return mix32(MB1_SEED ^ (t * 0x85EBCA6Bu + 1u)); }

static inline int64_t mono_ns(void) {
    struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}
static inline int64_t thread_cpu_ns(void) {
    struct timespec ts; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static __attribute__((noinline)) void triad(uint32_t *restrict a, const uint32_t *restrict b,
                                            const uint32_t *restrict c, size_t n) {
    for (size_t i = 0; i < n; i++) a[i] = b[i] + (uint32_t)MB1_MULT_K * c[i];
}
#define COMPILER_BARRIER() __asm__ __volatile__("" ::: "memory")

typedef struct { uint32_t *a, *b, *c; size_t elems; } arrays_t;

static int arrays_init(arrays_t *ar, uint32_t t, size_t elems) {
    size_t bytes = elems * sizeof(uint32_t);
    ar->elems = elems;
    ar->a = aligned_alloc(64, bytes); ar->b = aligned_alloc(64, bytes); ar->c = aligned_alloc(64, bytes);
    if (!ar->a || !ar->b || !ar->c) return 0;
    uint32_t s = thread_seed(t);
    for (size_t i = 0; i < elems; i++) {  /* touching every page here keeps page faults out of the measured run */
        ar->a[i] = 0;
        ar->b[i] = mix32(s ^ (uint32_t)i);
        ar->c[i] = mix32(s + (uint32_t)i * 0x9E3779B9u + 1u);
    }
    return 1;
}
static void arrays_sums(const arrays_t *ar, uint64_t *sum64, uint32_t *xor32) {
    uint64_t s = 0; uint32_t x = 0;
    for (size_t i = 0; i < ar->elems; i++) { s += ar->a[i]; x ^= ar->a[i]; }
    *sum64 = s; *xor32 = x;
}

/* One unit = MB1_UNIT_ELEMS triad elements. bw walks a fresh 1 Mi-element segment; cpu repeats the tiny arrays. */
static void run_unit(arrays_t *ar, int bw, size_t *seg) {
    if (bw) {
        size_t off = *seg * MB1_UNIT_ELEMS;
        triad(ar->a + off, ar->b + off, ar->c + off, MB1_UNIT_ELEMS);
        COMPILER_BARRIER();
        *seg = (*seg + 1) % (ar->elems / MB1_UNIT_ELEMS);
    } else {
        for (size_t r = 0; r < MB1_UNIT_ELEMS / MB1_ARRAY_ELEMS_CPU; r++) {
            triad(ar->a, ar->b, ar->c, MB1_ARRAY_ELEMS_CPU);
            COMPILER_BARRIER();
        }
    }
}

/* ---- worker threads ---- */
typedef struct {
    uint32_t t; int bw; int64_t t0, dur_ns; int nbins;
    arrays_t ar; uint64_t *units; int64_t *cpu_ns; uint64_t total_units; int ok;
} worker_t;
static volatile sig_atomic_t g_stop = 0;
static void on_signal(int s) { (void)s; g_stop = 1; }

static void *worker_main(void *arg) {
    worker_t *w = arg;
    sigset_t set; sigemptyset(&set); sigaddset(&set, SIGTERM); sigaddset(&set, SIGINT);
    pthread_sigmask(SIG_BLOCK, &set, NULL);
    size_t seg = 0;
    int64_t last_cpu = thread_cpu_ns();
    while (!g_stop) {
        int64_t now = mono_ns() - w->t0;
        if (now < 0) { struct timespec ts = {0, 200000}; nanosleep(&ts, NULL); continue; }
        if (now >= w->dur_ns) break;
        run_unit(&w->ar, w->bw, &seg);
        int64_t done = mono_ns() - w->t0, cpu = thread_cpu_ns();
        int bin = (int)(done / 1000000000LL);
        if (bin >= w->nbins) bin = w->nbins - 1;
        w->units[bin]++; w->cpu_ns[bin] += cpu - last_cpu; last_cpu = cpu;
        w->total_units++;
    }
    return NULL;
}

static void placement_json(FILE *f) {
    cpu_set_t set; CPU_ZERO(&set);
    fprintf(f, "\"affinity\":[");
    int first = 1;
    if (sched_getaffinity(0, sizeof set, &set) == 0)
        for (int c = 0; c < CPU_SETSIZE; c++) if (CPU_ISSET(c, &set)) { fprintf(f, first ? "%d" : ",%d", c); first = 0; }
    int pol = sched_getscheduler(0);
    const char *pn = pol == SCHED_OTHER ? "SCHED_OTHER" : pol == SCHED_BATCH ? "SCHED_BATCH" :
                     pol == SCHED_IDLE ? "SCHED_IDLE" : pol == SCHED_FIFO ? "SCHED_FIFO" :
                     pol == SCHED_RR ? "SCHED_RR" : "OTHER_UNKNOWN";
    errno = 0; int nice = getpriority(PRIO_PROCESS, 0);
    fprintf(f, "],\"policy\":\"%s\",\"nice\":%d,\"online_cpus\":%ld", pn, nice, sysconf(_SC_NPROCESSORS_ONLN));
}
static long status_kb(const char *key) {
    FILE *f = fopen("/proc/self/status", "r"); char line[256]; long v = -1;
    if (!f) return -1;
    size_t k = strlen(key);
    while (fgets(line, sizeof line, f)) if (!strncmp(line, key, k)) { v = atol(line + k); break; }
    fclose(f); return v;
}

/* ---- deterministic victim probe: dependent pointer chase over one random cycle (Sattolo, hash-driven) ---- */
static uint64_t chase(uint32_t *nodes, size_t n, uint64_t steps, uint32_t *final_idx) {
    uint32_t idx = 0;
    const size_t stride = MB1_PROBE_NODE_BYTES / sizeof(uint32_t);
    for (uint64_t s = 0; s < steps; s++) idx = nodes[(size_t)idx * stride];
    *final_idx = idx;
    (void)n;
    return steps;
}
static uint32_t *chase_build(size_t bytes) {
    size_t n = bytes / MB1_PROBE_NODE_BYTES, stride = MB1_PROBE_NODE_BYTES / sizeof(uint32_t);
    uint32_t *nodes = aligned_alloc(64, bytes), *perm = malloc(n * sizeof(uint32_t));
    if (!nodes || !perm) return NULL;
    for (size_t i = 0; i < n; i++) perm[i] = (uint32_t)i;
    for (size_t i = n - 1; i > 0; i--) {  /* Sattolo: a single cycle through every node */
        size_t j = mix32(MB1_SEED ^ (uint32_t)i * 0x9E3779B1u) % i;
        uint32_t tmp = perm[i]; perm[i] = perm[j]; perm[j] = tmp;
    }
    /* successor of perm[i] is perm[i+1]: link the cycle in permutation order */
    for (size_t i = 0; i < n; i++) nodes[(size_t)perm[i] * stride] = perm[(i + 1) % n];
    free(perm);
    return nodes;
}

static int selftest(void) {
    for (uint32_t t = 0; t < 2; t++) {
        for (int bw = 0; bw < 2; bw++) {
            arrays_t ar;
            if (!arrays_init(&ar, t, bw ? MB1_ARRAY_ELEMS_BW : MB1_ARRAY_ELEMS_CPU)) return 1;
            size_t seg = 0, units = bw ? ar.elems / MB1_UNIT_ELEMS : 1;
            for (size_t u = 0; u < units; u++) run_unit(&ar, bw, &seg);
            uint64_t s; uint32_t x; arrays_sums(&ar, &s, &x);
            printf("SELFTEST %s %u %llu %u\n", bw ? "bw" : "cpu", t, (unsigned long long)s, x);
            free(ar.a); free(ar.b); free(ar.c);
        }
    }
    static const struct { const char *name; size_t bytes; } kinds[] = {{"l2", MB1_PROBE_L2_BYTES}, {"dram", MB1_PROBE_DRAM_BYTES}};
    for (int k = 0; k < 2; k++) {
        uint32_t *nodes = chase_build(kinds[k].bytes), fin;
        if (!nodes) return 1;
        chase(nodes, kinds[k].bytes / MB1_PROBE_NODE_BYTES, 1000003, &fin);
        printf("SELFTEST chase %s %u\n", kinds[k].name, fin);
        free(nodes);
    }
    return 0;
}

static int probe(const char *kind, int duration_s, const char *out_path) {
    size_t bytes = !strcmp(kind, "l2") ? MB1_PROBE_L2_BYTES : !strcmp(kind, "dram") ? MB1_PROBE_DRAM_BYTES : 0;
    if (!bytes || duration_s < 1 || duration_s > 600) { fprintf(stderr, "mb1 probe: --kind l2|dram --duration-s 1..600\n"); return 2; }
    uint32_t *nodes = chase_build(bytes), fin = 0;
    if (!nodes) return 3;
    size_t n = bytes / MB1_PROBE_NODE_BYTES;
    chase(nodes, n, 200000, &fin);  /* warm-up */
    FILE *f = fopen(out_path, "wx");
    if (!f) { fprintf(stderr, "mb1 probe: cannot create %s\n", out_path); return 5; }
    fprintf(f, "{\"kind\":\"mb_probe_header\",\"schema\":\"mb-events-1\",\"mb_version\":\"%s\",\"probe\":\"%s\",\"bytes\":%zu,", MB1_VERSION, kind, bytes);
    placement_json(f); fprintf(f, "}\n");
    int64_t t0 = mono_ns(), next = t0 + 1000000000LL; uint64_t steps = 0, bin_steps = 0; int bin = 0;
    while (bin < duration_s && !g_stop) {
        chase(nodes, n, 50000, &fin); steps += 50000; bin_steps += 50000;
        int64_t now = mono_ns();
        if (now >= next) {
            fprintf(f, "{\"bin\":%d,\"loads\":%llu,\"elapsed_ns\":%lld}\n", bin, (unsigned long long)bin_steps, (long long)(now - (next - 1000000000LL)));
            bin++; bin_steps = 0; next += 1000000000LL;
        }
    }
    fprintf(f, "{\"kind\":\"mb_probe_footer\",\"total_loads\":%llu,\"final_idx\":%u,\"clean_exit\":true}\n", (unsigned long long)steps, fin);
    fclose(f);
    return 0;
}

int main(int argc, char **argv) {
    int threads = 0, duration_s = 0, wait_go = 1;
    const char *out_path = NULL, *mode = NULL, *kind = NULL;
    int do_selftest = 0, do_probe = 0;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--selftest")) do_selftest = 1;
        else if (!strcmp(argv[i], "probe")) do_probe = 1;
        else if (!strcmp(argv[i], "--kind") && i + 1 < argc) kind = argv[++i];
        else if (!strcmp(argv[i], "--mode") && i + 1 < argc) mode = argv[++i];
        else if (!strcmp(argv[i], "--threads") && i + 1 < argc) threads = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--duration-s") && i + 1 < argc) duration_s = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--out") && i + 1 < argc) out_path = argv[++i];
        else if (!strcmp(argv[i], "--no-go-wait")) wait_go = 0;
        else { fprintf(stderr, "mb1: unknown or incomplete argument %s\n", argv[i]); return 2; }
    }
    struct sigaction sa; memset(&sa, 0, sizeof sa); sa.sa_handler = on_signal;
    sigaction(SIGTERM, &sa, NULL); sigaction(SIGINT, &sa, NULL);
    if (do_selftest) return selftest();
    if (do_probe) return kind && out_path ? probe(kind, duration_s, out_path) : 2;
    int bw = mode && !strcmp(mode, "bw");
    if (!mode || (!bw && strcmp(mode, "cpu")) || threads < 1 || threads > MB1_MAX_THREADS ||
        duration_s < 1 || duration_s > MB1_MAX_DURATION_S || !out_path) {
        fprintf(stderr, "mb1: need --mode bw|cpu --threads 1..%d --duration-s 1..%d --out FILE\n", MB1_MAX_THREADS, MB1_MAX_DURATION_S);
        return 2;
    }
    int64_t dur_ns = (int64_t)duration_s * 1000000000LL;
    int nbins = duration_s + 2;
    worker_t *w = calloc((size_t)threads, sizeof *w);
    for (int i = 0; i < threads; i++) {
        w[i].t = (uint32_t)i; w[i].bw = bw; w[i].dur_ns = dur_ns; w[i].nbins = nbins;
        w[i].units = calloc((size_t)nbins, sizeof(uint64_t)); w[i].cpu_ns = calloc((size_t)nbins, sizeof(int64_t));
        if (!w[i].units || !w[i].cpu_ns || !arrays_init(&w[i].ar, (uint32_t)i, bw ? MB1_ARRAY_ELEMS_BW : MB1_ARRAY_ELEMS_CPU)) {
            fprintf(stderr, "mb1: allocation failed\n"); return 3;
        }
    }
    printf("MB_READY\n"); fflush(stdout);
    if (wait_go) {
        char line[64];
        if (!fgets(line, sizeof line, stdin) || strncmp(line, "GO", 2) != 0) { fprintf(stderr, "mb1: no GO\n"); return 4; }
    }
    struct rusage ru0; getrusage(RUSAGE_SELF, &ru0);
    int64_t t0 = mono_ns() + MB1_START_DELAY_NS;
    printf("MB_STARTED %lld\n", (long long)t0); fflush(stdout);
    pthread_t th[MB1_MAX_THREADS]; int created = 0;
    for (int i = 0; i < threads; i++) {
        w[i].t0 = t0;
        if (pthread_create(&th[i], NULL, worker_main, &w[i]) != 0) {
            fprintf(stderr, "mb1: could not start worker %d\n", i);
            g_stop = 1;
            for (int j = 0; j < created; j++) pthread_join(th[j], NULL);
            return 7;
        }
        created++;
    }
    while (!g_stop && mono_ns() < t0 + dur_ns) { struct timespec ts = {0, 20000000}; nanosleep(&ts, NULL); }
    int64_t stop_rel = mono_ns() - t0; int stopped_early = g_stop != 0;
    g_stop = 1;
    for (int i = 0; i < threads; i++) pthread_join(th[i], NULL);
    struct rusage ru1; getrusage(RUSAGE_SELF, &ru1);
    int64_t end_rel = stopped_early ? stop_rel : dur_ns;

    FILE *f = fopen(out_path, "wx");
    if (!f) { fprintf(stderr, "mb1: cannot create %s: %s\n", out_path, strerror(errno)); return 5; }
    size_t elems = bw ? MB1_ARRAY_ELEMS_BW : MB1_ARRAY_ELEMS_CPU;
    fprintf(f, "{\"kind\":\"mb_header\",\"schema\":\"mb-events-1\",\"mb_version\":\"%s\",\"mode\":\"%s\",\"threads\":%d,"
               "\"duration_s\":%d,\"t0_monotonic_ns\":%lld,\"end_rel_ns\":%lld,\"stopped_early\":%s,\"array_elems\":%zu,"
               "\"unit_elems\":%d,\"footprint_bytes_per_thread\":%zu,\"vm_hwm_kb\":%ld,\"vm_rss_kb\":%ld,\"minor_faults_during_run\":%ld,"
               "\"major_faults_during_run\":%ld,",
            MB1_VERSION, bw ? "bw" : "cpu", threads, duration_s, (long long)t0, (long long)end_rel,
            stopped_early ? "true" : "false", elems, MB1_UNIT_ELEMS, 3 * elems * sizeof(uint32_t), status_kb("VmHWM:"),
            status_kb("VmRSS:"), ru1.ru_minflt - ru0.ru_minflt, ru1.ru_majflt - ru0.ru_majflt);
    placement_json(f); fprintf(f, "}\n");
    size_t records = 0;
    for (int i = 0; i < threads; i++)
        for (int b = 0; b < nbins; b++)
            if (w[i].units[b] || w[i].cpu_ns[b]) {
                fprintf(f, "{\"t\":%d,\"b\":%d,\"units\":%llu,\"cpu_ns\":%lld}\n", i, b, (unsigned long long)w[i].units[b], (long long)w[i].cpu_ns[b]);
                records++;
            }
    for (int i = 0; i < threads; i++) {
        uint64_t s; uint32_t x; arrays_sums(&w[i].ar, &s, &x);
        fprintf(f, "{\"kind\":\"mb_checksum\",\"t\":%d,\"sum64\":%llu,\"xor32\":%u,\"total_units\":%llu}\n", i,
                (unsigned long long)s, x, (unsigned long long)w[i].total_units);
    }
    fprintf(f, "{\"kind\":\"mb_footer\",\"records\":%zu,\"clean_exit\":true}\n", records);
    if (fclose(f) != 0) { fprintf(stderr, "mb1: log write failed\n"); return 6; }
    printf("MB_DONE %zu\n", records); fflush(stdout);
    return 0;
}
