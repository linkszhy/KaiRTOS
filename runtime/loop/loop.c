#include "kairtos/control.h"
#include <math.h>

static int sample_task(void *context, uint64_t now_ms)
{
    kr_loop *loop = context;
    kr_cart_io *io = &loop->config.io;
    kr_sample s = {0};
    if (io->read(io->context, now_ms, &s) || s.sampled_ms > now_ms ||
        !isfinite(s.x_m) || !isfinite(s.v_mps) ||
        !isfinite(s.pitch_rad) || !isfinite(s.rate_rad_s))
        return -1;
    return kr_push(&loop->history, &s);
}

static int control_task(void *context, uint64_t now_ms)
{
    kr_loop *loop = context;
    const kr_config *cfg = &loop->config;
    /* 启动阶段历史尚未填满，目标时刻钳在零，防止无符号数下溢。 */
    const uint64_t target = now_ms < cfg->delay_ms ? 0 : now_ms - cfg->delay_ms;
    kr_frame f = {.now_ms = now_ms, .request_N = NAN};
    if (kr_at(&loop->history, target, &f.obs))
        return -1;

    const uint64_t age = now_ms - f.obs.sampled_ms;
    if (age > cfg->max_age_ms ||
        cfg->controller.compute(cfg->controller.context, &f.obs, age, &f.request_N) ||
        !isfinite(f.request_N))
        return -1;

    f.applied_N = fmax(-cfg->force_limit_N, fmin(cfg->force_limit_N, f.request_N));
    if (cfg->io.write(cfg->io.context, f.applied_N))
        return -1;
    loop->frame = f;
    loop->updated = true;
    return 0;
}

int kr_init(kr_loop *loop, const kr_config *cfg)
{
    if (!loop || !cfg || !cfg->io.read || !cfg->io.write || !cfg->io.disable ||
        !cfg->controller.compute || !cfg->period_ms ||
        cfg->delay_ms >= KR_HISTORY_SIZE || cfg->delay_ms > cfg->max_age_ms ||
        !isfinite(cfg->force_limit_N) || cfg->force_limit_N <= 0)
        return -1;

    *loop = (kr_loop){.config = *cfg};
    if (kr_every(&loop->scheduler, 1, sample_task, loop) ||
        kr_every(&loop->scheduler, cfg->period_ms, control_task, loop))
        return -1;
    loop->active = true;
    return 0;
}

void kr_stop(kr_loop *loop)
{
    if (loop && loop->active) {
        loop->active = false;
        loop->config.io.disable(loop->config.io.context);
    }
}

int kr_step(kr_loop *loop, uint64_t now_ms)
{
    if (!loop || !loop->active)
        return -1;
    loop->updated = false;
    /* 此闭环要求从零开始逐毫秒推进，避免静默丢失物理步。 */
    const kr_scheduler *s = &loop->scheduler;
    if ((!s->started && now_ms != 0) ||
        (s->started && now_ms - s->last_ms != 1) || kr_tick(&loop->scheduler, now_ms)) {
        kr_stop(loop);
        return -1;
    }
    return 0;
}
