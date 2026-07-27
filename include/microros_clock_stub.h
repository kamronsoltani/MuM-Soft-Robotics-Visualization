#ifndef MICROROS_CLOCK_STUB_H
#define MICROROS_CLOCK_STUB_H

#include <time.h>

#ifndef CLOCK_REALTIME
#define CLOCK_REALTIME 0
#endif

#ifndef CLOCK_MONOTONIC
#define CLOCK_MONOTONIC 1
#endif

int clock_gettime(clockid_t clk_id, struct timespec *tp);

#endif
