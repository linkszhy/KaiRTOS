#ifndef KAIRTOS_BALANCE_H
#define KAIRTOS_BALANCE_H
#include "kairtos/control.h"
#ifdef __cplusplus
extern "C" {
#endif
int feedback(void *context, const kr_sample *s, uint64_t age_ms, double *force_N);
#ifdef __cplusplus
}
#endif
#endif
