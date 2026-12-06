/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright GlassineOS contributors */
/* The ctl 4 GPU programs are built per knob set (epd-gpu.c, b4_key): the payback knobs'
 * code is behind XDCW, XPREST, XPSEP, XHSAT. This test
 *   - writes the visit, lane and drive sources to the file named by argv[2] (run.sh
 *     preprocesses them with glsl-pp.py and compares the all-off text with the frozen
 *     hash of the programs of a build without the knobs), and
 *   - builds every one of the 32 knob sets' programs on the GPU (exit 77: no GPU). */
#include "../epd-gpu.c"

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: %s eink_waveform.wbf [sources-out]\n", argv[0]); return 2; }
    if (argc > 2) {
        FILE *o = fopen(argv[2], "w");
        if (!o) { perror(argv[2]); return 2; }
        fprintf(o, "@@@ visit\n%s@@@ lane\n%s@@@ drive\n%s", b4_visit_cs, b4_lane_cs, b4_drive_cs);
        fclose(o);
    }
    FILE *f = fopen(argv[1], "rb");
    if (!f) { perror(argv[1]); return 2; }
    static uint8_t wbf[1 << 20];
    size_t n = fread(wbf, 1, sizeof wbf, f);
    fclose(f);
    static epd_engine E;
    if (epd_init(&E, wbf, n, 24)) { fprintf(stderr, "bad waveform file\n"); return 2; }
    epd_gpu *g = epd_gpu_open(&E);
    if (!g || epd_gpu_stag_open(g) || epd_gpu_bp4_open(g)) { printf("epd-gpu-variants: skipped (no GPU stagger / ctl 4 programs)\n"); return 77; }
    int bad = 0;
    for (int key = 1; key < B4_NKEY; key++)
        if (b4_variant(g, key)) { printf("FAIL: the programs of knob set %d (dc_wide %d, dc_pay_rest %d, dc_pay_sep %d, hammer_sat %d) did not build\n",
                                         key, key & 1, key >> 1 & 3, key >> 3 & 1, key >> 4 & 1); bad++; }
    if (g->glGetError() != GL_NO_ERROR) { printf("FAIL: a GL error after the builds\n"); bad++; }
    epd_gpu_close(g);
    printf("epd-gpu-variants: %s (%d knob sets built)\n", bad ? "FAILED" : "ok", B4_NKEY);
    return bad != 0;
}
