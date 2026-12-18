#include "kairtos/clock.h"
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { N = 400 };
static int compare(const void *a, const void *b)
{
    uint64_t x = *(const uint64_t *)a, y = *(const uint64_t *)b;
    return (x > y) - (x < y);
}

int main(int argc, char **argv)
{
    if (argc > 2 || (argc == 2 && strcmp(argv[1], "--csv"))) {
        fprintf(stderr, "usage: %s [--csv]\n", argv[0]);
        return 2;
    }
    uint64_t base, actual[N], late[N];
    const uint64_t period = 5000000;
    if (kr_clock_ns(&base))
        return 1;
    for (int i = 0; i < N; ++i) {
        uint64_t planned = base + (i + 1) * period;
        if (kr_wait_until_ns(planned, &actual[i]) || actual[i] < planned)
            return 1;
        late[i] = actual[i] - planned;
    }
    /* 测量结束再打印，避免终端速度改变下一次唤醒。 */
    if (argc == 2) {
        puts("planned_ns,actual_ns,late_ns");
        for (int i = 0; i < N; ++i)
            printf("%" PRIu64 ",%" PRIu64 ",%" PRIu64 "\n",
                   (i + 1) * period, actual[i] - base, late[i]);
    }
    qsort(late, N, sizeof(*late), compare);
    fprintf(argc == 2 ? stderr : stdout,
            "samples=%d period_ms=5 late_us p50=%.3f p99=%.3f max=%.3f\n",
            N, late[199] / 1000.0, late[395] / 1000.0, late[399] / 1000.0);
    return 0;
}
