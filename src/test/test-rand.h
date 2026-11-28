/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* test-rand.h — rand()/srand() as glibc makes them (random_r TYPE_3: the
 * 31-word additive feedback, seeded by 16807 mod 2^31 - 1, 310 discarded),
 * so a test's random inputs, and the fixed reference values hashed from them
 * (ref/unified-ref.txt), are the same with any libc (musl's rand() is an
 * LCG). Include after the system headers and the engine sources: only the
 * test's own rand() calls are replaced. */
#ifndef TEST_RAND_H
#define TEST_RAND_H
#include <stdint.h>
#include <stdlib.h>

static uint32_t tr_r[34];
static int tr_i;                        /* (tr_r is a ring: the next word's slot) */
static int tr_seeded;

static inline void tr_srand(unsigned seed)
{
    int32_t w[34];
    w[0] = (int32_t)(seed ? seed : 1);
    for (int i = 1; i < 31; i++) {      /* (16807 * w mod 2^31 - 1, Schrage's form as glibc) */
        int32_t hi = w[i - 1] / 127773, lo = w[i - 1] % 127773;
        w[i] = 16807 * lo - 2836 * hi;
        if (w[i] < 0) w[i] += 2147483647;
    }
    for (int i = 31; i < 34; i++) w[i] = w[i - 31];
    for (int i = 0; i < 34; i++) tr_r[i] = (uint32_t)w[i];
    tr_i = 0;                           /* (the slot of word 34 - 34) */
    tr_seeded = 1;
    for (int i = 0; i < 310; i++) {     /* (glibc's discards) */
        uint32_t v = tr_r[(tr_i + 3) % 34] + tr_r[(tr_i + 31) % 34];
        tr_r[tr_i] = v;
        tr_i = (tr_i + 1) % 34;
    }
}

static inline int tr_rand(void)
{
    if (!tr_seeded) tr_srand(1);
    uint32_t v = tr_r[(tr_i + 3) % 34] + tr_r[(tr_i + 31) % 34];   /* (word k = word k-31 + word k-3) */
    tr_r[tr_i] = v;
    tr_i = (tr_i + 1) % 34;
    return (int)(v >> 1);
}

#undef rand
#undef srand
#define rand() tr_rand()
#define srand(s) tr_srand(s)
#endif
