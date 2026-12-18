#include "kairtos/runtime.h"
#include <inttypes.h>
#include <stdio.h>

/* 只用一个线程。三个任务共享同一个函数，每个任务带自己的数据。 */
typedef struct {
    const char *name;
    unsigned calls;
} counter;

static int show(void *context, uint64_t t)
{
    counter *c = context;  /* 还原注册时传入的指针 */
    ++c->calls;
    printf("%2" PRIu64 " ms  %-8s  #%u\n", t, c->name, c->calls);
    return 0;
}

int main(void)
{
    kr_scheduler s = {0};
    counter sensor = {"sensor", 0}, control = {"control", 0}, log = {"log", 0};
    if (kr_every(&s, 1, show, &sensor) ||
        kr_every(&s, 5, show, &control) ||
        kr_every(&s, 20, show, &log))
        return 1;

    for (uint64_t t = 0; t <= 20; ++t)
        if (kr_tick(&s, t))
            return 1;
    printf("sensor=%u control=%u log=%u\n", sensor.calls, control.calls, log.calls);
    return 0;
}
