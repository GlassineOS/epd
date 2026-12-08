/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* epd_test_pin_old(): the melt and DC-record knobs as they were before the shipped melt defaults (2026-12-08:
 * melt_rail 4, melt_seq = EPD_MELT_SEQ_DEFAULT, dc_pay_melt 0, dc_pay_white 0, dc_leak 20, dc_pay_idle 4). The tests
 * that freeze a hash of "the engine before the knob" or compare tables with the own-curve counts call it first, so the
 * frozen values keep their meaning; the shipped defaults have their own checks (epd-meltseq-test, epd-knobs-test). */
#ifndef EPD_TEST_PIN_H
#define EPD_TEST_PIN_H
#include "../epd-engine.h"
static inline void epd_test_pin_old(void)
{
    char err[160];
    epd_dc_leak = 0; epd_dc_pay_idle = 0; epd_melt_rail = 0; epd_dc_pay_melt = 4; epd_dc_pay_white = 1;
    epd_melt_seq_set("counts", err, sizeof err);
}
#endif
