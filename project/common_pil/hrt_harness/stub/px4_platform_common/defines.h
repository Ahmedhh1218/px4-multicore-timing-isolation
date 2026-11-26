#pragma once
#define __EXPORT
#define PX4_ERR(...) fprintf(stderr, __VA_ARGS__)
#define PX4_DEBUG(...)
#define PX4_INFO(...) fprintf(stderr, __VA_ARGS__)
#include <stdio.h>
