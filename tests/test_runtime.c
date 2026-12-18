#include "kairtos/control.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, #expr); exit(1); \
} } while (0)

static int count(void *context, uint64_t now)
{
    (void)now;
    ++*(int *)context;
    return 0;
}
static int fail(void *context, uint64_t now)
{
    (void)context;
    (void)now;
    return -1;
}

static void test_scheduler(void)
{
    kr_scheduler s = {0};
    int a = 0, b = 0, c = 0;
    CHECK(kr_every(&s, 0, count, &a));
    CHECK(kr_every(&s, 1, NULL, NULL));
    CHECK(!kr_every(&s, 1, count, &a));
    CHECK(!kr_every(&s, 5, count, &b));
    CHECK(!kr_every(&s, 20, count, &c));
    for (unsigned i = 0; i < 1000; ++i)
        CHECK(!kr_tick(&s, i));
    CHECK(a == 1000 && b == 200 && c == 50);
    CHECK(kr_tick(&s, 999) && kr_tick(&s, 20));
    CHECK(kr_every(&s, 1, count, &a));
    kr_scheduler full = {0};
    for (int i = 0; i < KR_MAX_TASKS; ++i)
        CHECK(!kr_every(&full, 1, count, &a));
    CHECK(kr_every(&full, 1, count, &a));
    kr_scheduler stop = {0};
    CHECK(!kr_every(&stop, 1, fail, NULL));
    CHECK(!kr_every(&stop, 1, count, &a));
    CHECK(kr_tick(&stop, 0) && kr_tick(&stop, 1) && a == 1000);
    puts("PASS scheduler / counts, bounds, time and callback failure");
}

static void test_history(void)
{
    kr_history h = {0};
    kr_sample out;
    CHECK(kr_at(&h, 0, &out));
    for (unsigned i = 0; i < KR_HISTORY_SIZE + 2; ++i) {
        kr_sample sample = {.sampled_ms = i * 2, .x_m = i};
        CHECK(!kr_push(&h, &sample));
        CHECK(kr_push(&h, &sample));
    }
    CHECK(h.count == KR_HISTORY_SIZE && kr_at(&h, 3, &out));
    CHECK(!kr_at(&h, 5, &out) && out.sampled_ms == 4 && out.x_m == 2);
    CHECK(!kr_at(&h, UINT64_MAX, &out) && out.x_m == KR_HISTORY_SIZE + 1);
    puts("PASS buffer / empty, duplicate, wrap and lookup");
}

/* 用内存变量模拟设备。测试完全不经过物理模型或 C++。 */
enum fault { OK, BAD_READ, FUTURE, INVALID, BAD_COMPUTE, NAN_CMD, BAD_WRITE, OLD };
typedef struct {
    enum fault fault;
    int writes, disables;
    double output;
} fake;

static int read_fake(void *ctx, uint64_t now, kr_sample *s)
{
    fake *d = ctx;
    if (d->fault == BAD_READ)
        return -1;
    s->sampled_ms = now + (d->fault == FUTURE);
    if (d->fault == INVALID)
        s->pitch_rad = NAN;
    if (d->fault == OLD && now >= 2)
        s->sampled_ms = now - 1;
    return 0;
}

static int compute_fake(void *ctx, const kr_sample *s, uint64_t age, double *out)
{
    fake *d = ctx;
    (void)s;
    (void)age;
    *out = d->fault == NAN_CMD ? NAN : -100;
    return d->fault == BAD_COMPUTE ? -1 : 0;
}

static int write_fake(void *ctx, double force)
{
    fake *d = ctx;
    if (d->fault == BAD_WRITE)
        return -1;
    ++d->writes;
    d->output = force;
    return 0;
}

static void disable_fake(void *ctx)
{
    fake *d = ctx;
    ++d->disables;
    d->output = 0;
}

static void test_loop(void)
{
    fake d = {0};
    kr_config cfg = {
        .io = {&d, read_fake, write_fake, disable_fake},
        .controller = {compute_fake, &d}, .delay_ms = 0, .max_age_ms = 3,
        .period_ms = 5, .force_limit_N = 20
    };
    kr_loop l = {0};
    CHECK(!kr_init(&l, &cfg));
    CHECK(!kr_step(&l, 0) && l.updated && d.output == -20);
    CHECK(!kr_step(&l, 1) && !l.updated && d.writes == 1);
    CHECK(kr_step(&l, 3) && d.disables == 1 && d.output == 0);
    kr_stop(&l);
    CHECK(kr_step(&l, 4) && d.disables == 1);
    for (int f = BAD_READ; f <= BAD_WRITE; ++f) {
        d = (fake){.fault = (enum fault)f};
        CHECK(!kr_init(&l, &cfg));
        CHECK(kr_step(&l, 0) && !l.active && d.disables == 1 && !d.writes);
    }
    d = (fake){.fault = OLD};
    CHECK(!kr_init(&l, &cfg));
    CHECK(!kr_step(&l, 0) && !kr_step(&l, 1) && kr_step(&l, 2));
    CHECK(d.disables == 1);
    /* 在目标 1 ms 处缺帧。缓存只能回退到 0 ms，实龄超过 3 ms。 */
    d = (fake){0};
    cfg.delay_ms = 3;
    cfg.period_ms = 4;
    CHECK(!kr_init(&l, &cfg));
    for (int i = 0; i < 4; ++i)
        CHECK(!kr_step(&l, i));
    l.history.slots[1].sampled_ms = 0; /* 人为移除 1 ms 的观测 */
    CHECK(kr_step(&l, 4) && d.disables == 1 && d.writes == 1);
    cfg.delay_ms = 4;
    CHECK(kr_init(&l, &cfg));
    cfg.delay_ms = 0;
    cfg.force_limit_N = NAN;
    CHECK(kr_init(&l, &cfg));
    puts("PASS loop / hold, clamp, time gaps, stale data, invalid values and disable");
}

int main(void)
{
    test_scheduler();
    test_history();
    test_loop();
    return 0;
}
