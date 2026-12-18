#include "kairtos/runtime.h"

int kr_every(kr_scheduler *s, uint32_t period_ms, kr_callback callback, void *context)
{
    if (!s || !period_ms || !callback || s->started || s->count >= KR_MAX_TASKS)
        return -1;
    s->tasks[s->count++] = (kr_task){period_ms, callback, context};
    return 0;
}

int kr_tick(kr_scheduler *s, uint64_t now_ms)
{
    if (!s || s->failed || (s->started && now_ms <= s->last_ms))
        return -1;
    s->started = true;
    s->last_ms = now_ms;
    /* 同一时刻按注册顺序执行。失败后停止派发，避免继续使用错误数据。 */
    for (size_t i = 0; i < s->count; ++i) {
        const kr_task *task = &s->tasks[i];
        if (now_ms % task->period_ms == 0 && task->run(task->context, now_ms) != 0) {
            s->failed = true;
            return -1;
        }
    }
    return 0;
}
