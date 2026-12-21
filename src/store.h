/* What the background has learned, kept in the last P flash sector across
 * resets (and reflashes: dsc-probe erases only the sectors an image
 * covers). The first start after a reset still identifies Rs and Ld; if
 * they match the stored ones, it is the same motor and the rest is taken
 * over (store_matches), else it learns from scratch. */
#ifndef STORE_H
#define STORE_H
#include <stdint.h>
#include "motor_params.h"

#define STORE_VERSION   1

typedef struct {
    uint16_t magic, version, words;
    motor_t motor;
    float rs0;                      /* Rs at commissioning */
    float j_theta[3], j_a;          /* live inertia model, the a in use */
    float at_r, at_b;               /* autotuner's result */
    uint16_t at_done;
    int16_t cf[4], hc[4];           /* cogging feedforward, HFI error map */
    uint16_t sum;                   /* of the words before it, Fletcher-like */
} store_t;

/* At boot: 1 and *s filled if the sector holds a valid record. */
int store_load(store_t *s);
/* Erase the sector and write *s (magic, version, words, sum set here).
 * Motor stopped: interrupts are off for the erase and the program, about
 * 20 ms. 0, or what went wrong. */
const char *store_save(store_t *s);
/* The same motor: Rs and Ld within 25 % of the stored ones. */
int store_matches(const store_t *s, const motor_t *m);
#endif
