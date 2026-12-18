#ifndef KAIRTOS_CART_H
#define KAIRTOS_CART_H
#include "kairtos/control.h"

typedef struct {
    kr_sample state;
    double held_N;
    bool disabled;
} sim_cart;

kr_cart_io sim_interface(sim_cart *cart);
void sim_advance_1ms(sim_cart *cart);
#endif
