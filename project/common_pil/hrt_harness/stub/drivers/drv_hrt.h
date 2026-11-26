#pragma once
/* Harness stub: struct and prototypes copied from pinned src/drivers/drv_hrt.h (d6f12ad), POSIX branch. */
#include <stdint.h>
#include <stdbool.h>
#include <time.h>
#include <queue.h>
#include <px4_platform_common/time.h>
typedef uint64_t hrt_abstime;
typedef void (*hrt_callout)(void *arg);
typedef struct hrt_call { struct sq_entry_s link; hrt_abstime deadline; hrt_abstime period; hrt_callout callout; void *arg; } *hrt_call_t;
#define LATENCY_BUCKET_COUNT 8
static inline hrt_abstime ts_to_abstime(const struct timespec *ts) { return ((hrt_abstime)ts->tv_sec * 1000000) + (ts->tv_nsec / 1000); }
static inline void abstime_to_ts(struct timespec *ts, hrt_abstime abstime) { ts->tv_sec = abstime / 1000000; ts->tv_nsec = (abstime % 1000000) * 1000; }
hrt_abstime hrt_absolute_time(void);
void hrt_call_after(struct hrt_call *entry, hrt_abstime delay, hrt_callout callout, void *arg);
void hrt_call_at(struct hrt_call *entry, hrt_abstime calltime, hrt_callout callout, void *arg);
void hrt_call_every(struct hrt_call *entry, hrt_abstime delay, hrt_abstime interval, hrt_callout callout, void *arg);
bool hrt_called(struct hrt_call *entry);
void hrt_cancel(struct hrt_call *entry);
void hrt_call_init(struct hrt_call *entry);
void hrt_call_delay(struct hrt_call *entry, hrt_abstime delay);
void hrt_init(void);
