#ifndef KAIRTOS_RUNTIME_H
#define KAIRTOS_RUNTIME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* A 负责。0 表示成功，非零表示本次执行失败。tick 的单位是毫秒。 */
#define KR_MAX_TASKS 8
typedef int (*kr_callback)(void *context, uint64_t now_ms);
typedef struct {
    uint32_t period_ms;
    kr_callback run;
    void *context;
} kr_task;

typedef struct {
    kr_task tasks[KR_MAX_TASKS];
    size_t count;
    uint64_t last_ms;
    bool started;
    bool failed;
} kr_scheduler;

/* 静态分配后用 {0} 初始化。运行时不允许重新注册或递归 tick。 */
int kr_every(kr_scheduler *s, uint32_t period_ms, kr_callback callback, void *context);
int kr_tick(kr_scheduler *s, uint64_t now_ms);

/* B 负责。仿真坐标向右为正，竖直为零。跨设备传输需另行编码。 */
typedef struct {
    uint64_t sampled_ms;
    double x_m, v_mps, pitch_rad, rate_rad_s;
} kr_sample;

#define KR_HISTORY_SIZE 128
typedef struct {
    kr_sample slots[KR_HISTORY_SIZE];
    size_t next, count;
} kr_history;

int kr_push(kr_history *h, const kr_sample *sample);
/* 取不晚于目标时刻的最新帧。目标早于最旧帧时返回失败。 */
int kr_at(const kr_history *h, uint64_t target_ms, kr_sample *out);

#ifdef __cplusplus
}
#endif
#endif
