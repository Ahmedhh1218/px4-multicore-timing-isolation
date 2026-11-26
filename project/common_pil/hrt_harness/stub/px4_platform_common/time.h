#pragma once
#include <time.h>
#define system_clock_gettime clock_gettime
__attribute__((visibility("default"))) int px4_clock_gettime(clockid_t clk_id, struct timespec *tp);
