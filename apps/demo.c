#include "configs/demo.h"
#include "controllers/balance/balance.h"
#include "hal/sim/cart.h"
#include "kairtos/clock.h"
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    uint32_t delay_ms;
    bool csv, paced;
} options;

static int parse(int argc, char **argv, options *opt)
{
    bool delay_set = false;
    for (int i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "--csv") && !opt->csv)
            opt->csv = true;
        else if (!strcmp(argv[i], "--paced") && !opt->paced)
            opt->paced = true;
        else if (!strcmp(argv[i], "--delay-ms") && !delay_set && i + 1 < argc) {
            const char *arg = argv[++i];
            if (!*arg || strspn(arg, "0123456789") != strlen(arg))
                return -1;
            unsigned long value = strtoul(arg, NULL, 10);
            if (value > DEMO_MAX_AGE_MS)
                return -1;
            opt->delay_ms = (uint32_t)value;
            delay_set = true;
        } else {
            return -1;
        }
    }
    return 0;
}

typedef struct {
    kr_frame f;
    double truth_deg;
} record;

static const double to_deg = 57.29577951308232;
static record logbook[DEMO_LENGTH_MS]; /* 最多每毫秒一行，退出闭环再写文件。 */

static void dump_csv(size_t count)
{
    puts("t_ms,sampled_ms,age_ms,pitch_deg,seen_deg,request_N,applied_N");
    for (size_t i = 0; i < count; ++i) {
        const kr_frame *f = &logbook[i].f;
        printf("%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%.9f,%.9f,%.9f,%.9f\n",
               f->now_ms, f->obs.sampled_ms, f->now_ms - f->obs.sampled_ms,
               logbook[i].truth_deg, f->obs.pitch_rad * to_deg, f->request_N, f->applied_N);
    }
}

int main(int argc, char **argv)
{
    options opt = {.delay_ms = 40};
    if (parse(argc, argv, &opt)) {
        fprintf(stderr, "usage: %s [--delay-ms 0..%u] [--csv] [--paced]\n",
                argv[0], DEMO_MAX_AGE_MS);
        return 2;
    }
    sim_cart cart = {0};
    kr_loop loop = {0};
    const kr_config config = {
        .io = sim_interface(&cart),
        .controller = {feedback, NULL},
        .delay_ms = opt.delay_ms,
        .max_age_ms = DEMO_MAX_AGE_MS,
        .period_ms = DEMO_PERIOD_MS,
        .force_limit_N = DEMO_LIMIT_N
    };
    if (kr_init(&loop, &config)) {
        fputs("invalid loop configuration\n", stderr);
        return 1;
    }

    uint64_t epoch = 0, worst_ns = 0, t = 0;
    size_t count = 0;
    double peak = 0;
    bool fell = false;
    if (opt.paced && kr_clock_ns(&epoch))
        goto error;
    for (t = 0; t <= DEMO_LENGTH_MS; ++t) {
        if (opt.paced) {
            uint64_t woke, target = epoch + t * 1000000;
            if (kr_wait_until_ns(target, &woke) || woke < target)
                goto error;
            if (woke - target > worst_ns)
                worst_ns = woke - target;
        }
        if (t == DEMO_KICK_MS)
            cart.state.rate_rad_s += DEMO_KICK_RAD_S;
        const double angle = cart.state.pitch_rad * to_deg;
        if (!isfinite(angle))
            goto error;
        peak = fmax(peak, fabs(angle));
        fell = fabs(angle) >= DEMO_FALL_DEG;
        if (fell || t == DEMO_LENGTH_MS)
            break;
        if (kr_step(&loop, t))
            goto error;
        if (opt.csv && loop.updated)
            logbook[count++] = (record){loop.frame, angle};
        sim_advance_1ms(&cart);
    }
    kr_stop(&loop);
    if (opt.csv)
        dump_csv(count);
    FILE *summary = opt.csv ? stderr : stdout;
    fprintf(summary, "mode=%s delay_ms=%u peak_deg=%.3f stop_ms=%" PRIu64 " result=%s",
            opt.paced ? "paced" : "virtual", opt.delay_ms, peak, t,
            fell ? "FELL" : "UPRIGHT");
    if (opt.paced)
        fprintf(summary, " worst_wake_us=%.3f", worst_ns / 1000.0);
    fputc('\n', summary);
    return 0;

error:
    kr_stop(&loop);
    fprintf(stderr, "clock, model or control failure at %" PRIu64 " ms\n", t);
    return 1;
}
