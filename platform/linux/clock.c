#define _POSIX_C_SOURCE 200809L
#include "kairtos/clock.h"
#include <errno.h>
#include <time.h>

#define NS_PER_SEC 1000000000ULL

int kr_clock_ns(uint64_t *out)
{
    struct timespec t;
    if (!out || clock_gettime(CLOCK_MONOTONIC, &t))
        return -1;
    *out = (uint64_t)t.tv_sec * NS_PER_SEC + (uint64_t)t.tv_nsec;
    return 0;
}

int kr_wait_until_ns(uint64_t target_ns, uint64_t *woke_ns)
{
    if (!woke_ns)
        return -1;
    const struct timespec target = {
        .tv_sec = (time_t)(target_ns / NS_PER_SEC),
        .tv_nsec = (long)(target_ns % NS_PER_SEC)
    };
    int rc;
    do {
        rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &target, NULL);
    } while (rc == EINTR);
    return rc ? -1 : kr_clock_ns(woke_ns);
}
