#include "hal/sim/cart.h"
#include <math.h>

static int read_cart(void *context, uint64_t now_ms, kr_sample *out)
{
    sim_cart *cart = context;
    if (cart->disabled)
        return -1;
    *out = cart->state;
    out->sampled_ms = now_ms;
    return 0;
}

static int write_cart(void *context, double force_N)
{
    sim_cart *cart = context;
    if (cart->disabled || !isfinite(force_N))
        return -1;
    cart->held_N = force_N;
    return 0;
}

static void disable_cart(void *context)
{
    sim_cart *cart = context;
    cart->held_N = 0.0;
    cart->disabled = true;
}

kr_cart_io sim_interface(sim_cart *cart)
{
    return (kr_cart_io){cart, read_cart, write_cart, disable_cart};
}

void sim_advance_1ms(sim_cart *cart)
{
    /* 点质量倒立摆。先更新速度，再用新速度更新位置。 */
    const double M = 1.0, m = 0.8, length = 0.28, g = 9.81, dt = 0.001;
    kr_sample *s = &cart->state;
    const double sn = sin(s->pitch_rad), cs = cos(s->pitch_rad);
    const double w = s->rate_rad_s;
    const double a = (cart->held_N + m * sn * (length * w * w - g * cs))
                   / (M + m * sn * sn);
    const double alpha = (g * sn - a * cs) / length;
    s->v_mps += a * dt;
    s->rate_rad_s += alpha * dt;
    s->x_m += s->v_mps * dt;
    s->pitch_rad += s->rate_rad_s * dt;
}
