#ifndef KAIRTOS_CONTROL_H
#define KAIRTOS_CONTROL_H
#include "kairtos/runtime.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 这里只定义教学小车的力接口。轮腿转矩需要独立的类型和适配器。 */
typedef struct {
    void *context;
    int (*read)(void *context, uint64_t now_ms, kr_sample *out);
    int (*write)(void *context, double force_N);
    void (*disable)(void *context);
} kr_cart_io;

typedef int (*kr_control_fn)(void *context, const kr_sample *obs,
                             uint64_t age_ms, double *request_N);
typedef struct {
    kr_control_fn compute;
    void *context;
} kr_controller;

typedef struct {
    kr_cart_io io;
    kr_controller controller;
    uint32_t delay_ms;
    uint32_t max_age_ms;
    uint32_t period_ms;
    double force_limit_N;
} kr_config;

typedef struct {
    uint64_t now_ms;
    kr_sample obs;
    double request_N, applied_N;
} kr_frame;

typedef struct {
    kr_config config;
    kr_scheduler scheduler;
    kr_history history;
    kr_frame frame;
    bool active;
    bool updated;
} kr_loop;

/* 对象必须保持原地址，初始化后内部回调持有指向该对象的指针。 */
int kr_init(kr_loop *loop, const kr_config *config);
int kr_step(kr_loop *loop, uint64_t now_ms);
void kr_stop(kr_loop *loop);

#ifdef __cplusplus
}
#endif
#endif
