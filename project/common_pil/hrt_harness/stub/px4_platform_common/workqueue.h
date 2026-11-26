#pragma once
#include <stdint.h>
typedef void (*worker_t)(void *arg);
struct work_s { void *dq[2]; worker_t worker; void *arg; uint64_t qtime; uint32_t delay; };
