#ifndef KAIRTOS_CLOCK_H
#define KAIRTOS_CLOCK_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
int kr_clock_ns(uint64_t *out);
int kr_wait_until_ns(uint64_t target_ns, uint64_t *woke_ns);
#ifdef __cplusplus
}
#endif
#endif
