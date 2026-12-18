#include "controllers/balance/balance.h"

// C 接口将 C++ 算法接到调度器。这个教学基线暂时不用观测年龄。
extern "C" int feedback(void *, const kr_sample *s, uint64_t, double *force_N)
{
    if (!s || !force_N)
        return -1;
    *force_N = 6.0 * s->x_m + 7.25 * s->v_mps
             + 49.0 * s->pitch_rad + 6.95 * s->rate_rad_s;
    return 0;
}
