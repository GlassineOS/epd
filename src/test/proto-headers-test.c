/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* The two installed protocol headers: either include order compiles, and the wire
 * (struct layouts, sizes, type numbers) is what the consumers were built against.
 * Compile-time only: the build failing is the test. ORDER=1: output first. */
#ifdef ORDER
#include "../glassine-epd-output-proto.h"
#include "../glassine-epd-proto.h"
#else
#include "../glassine-epd-proto.h"
#include "../glassine-epd-output-proto.h"
#endif
#include <stddef.h>
#include <stdio.h>

#define EQ(a, b) _Static_assert((a) == (b), #a " changed")
EQ(sizeof(struct glassine_epd_rect), 16);
EQ(sizeof(struct glassine_epd_msg), 548);
EQ(offsetof(struct glassine_epd_msg, type), 0);
EQ(offsetof(struct glassine_epd_msg, id), 4);
EQ(offsetof(struct glassine_epd_msg, width), 8);
EQ(offsetof(struct glassine_epd_msg, height), 12);
EQ(offsetof(struct glassine_epd_msg, stride), 16);
EQ(offsetof(struct glassine_epd_msg, format), 20);
EQ(offsetof(struct glassine_epd_msg, offset), 24);
EQ(offsetof(struct glassine_epd_msg, seq), 28);
EQ(offsetof(struct glassine_epd_msg, nrect), 32);
EQ(offsetof(struct glassine_epd_msg, rect), 36);
EQ(GLASSINE_EPD_MAXRECT, 32);
EQ(GLASSINE_EPD_PROTO_VERSION, 1);
EQ(GLASSINE_EPD_BUF, 1);
EQ(GLASSINE_EPD_FRAME, 2);
EQ(GLASSINE_EPD_DROP, 3);
EQ(GLASSINE_EPD_DONE, 4);
EQ(GLASSINE_EPD_DMABUF, 5);
EQ(GLASSINE_EPD_HELLO, 6);
EQ(GLASSINE_EPD_NEXT, 7);
EQ(GLASSINE_EPD_CURSOR_IMG, 8);
EQ(GLASSINE_EPD_CURSOR_POS, 9);
EQ(GLASSINE_EPD_SLEEP, 10);
EQ(GLASSINE_EPD_WAKE, 11);
EQ(GLASSINE_EPD_LUT, 12);
EQ(GLASSINE_EPD_BAND, 13);

int main(void) { puts("proto-headers-test: ok"); return 0; }
