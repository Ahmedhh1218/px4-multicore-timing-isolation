#pragma once
/* Harness stub: no HRT worker thread; hrt_call_invoke() is driven directly by the test. */
#include <px4_platform_common/workqueue.h>
static inline int hrt_work_queue(struct work_s *w, worker_t wk, void *a, uint32_t d) { w->worker = wk; w->arg = a; w->delay = d; return 0; }
static inline void hrt_work_cancel(struct work_s *w) { w->worker = 0; }
