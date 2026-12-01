// SPDX-License-Identifier: GPL-3.0-only
/* Modulator for the host tests (pcm_test.c, demod_bench.c, gate_test.c): symbols back into the
 * receiver's 4-bit IQ. */
#pragma once
#include <complex.h>
#include <math.h>
#include <stdint.h>

static double mod_rrc(double t) /* roll-off 0.5, t in symbols (demod_test's) */
{
    const double b = 0.5, pi = 3.14159265358979;
    if (fabs(t) < 1e-9) return 1 - b + 4 * b / pi;
    if (fabs(fabs(4 * b * t) - 1) < 1e-9)
        return b / sqrt(2) * ((1 + 2 / pi) * sin(pi / 4 / b) + (1 - 2 / pi) * cos(pi / 4 / b));
    return (sin(pi * t * (1 - b)) + 4 * b * t * cos(pi * t * (1 + b))) /
           (pi * t * (1 - 16 * b * b * t * t));
}

/* Two carriers' symbols (demod.c's packing, n[c] each; sym[1] NULL: the lower carrier alone) as
 * 4-bit IQ at 8 MS/s, len samples: pi/4-DQPSK through the root raised cosine, symbol 0 at sample
 * t0, the lower carrier at -620 kHz and the upper 2 MHz above, amp LSB each (rms about amp),
 * noise() (NULL: none) added to I and Q before the floor to 4 bits */
static void mod_iq(const uint8_t *const sym[2], const int n[2], int t0, double amp,
                   double (*noise)(void), uint8_t *iq, int len)
{
    static double complex sy[2][8192];
    static double h[16][13];
    if (!h[0][6])
        for (int f = 0; f < 16; ++f)
            for (int j = 0; j < 13; ++j) h[f][j] = mod_rrc(f / 16.0 + 6 - j);
    for (int c = 0; c < 2 && sym[c]; ++c) {
        sy[c][0] = 1;
        for (int m = 0; m < n[c]; ++m)
            sy[c][m + 1] =
                sy[c][m] * cexp(I * M_PI / 4 * (1 + 2 * (sym[c][m >> 2] >> (6 - 2 * (m & 3)) & 3)));
    }
    for (int i = 0; i < len; ++i) {
        int t = (i - t0) * 3, k0 = (t >> 4) - 6;
        double complex y = 0;
        for (int c = 0; c < 2 && sym[c]; ++c) {
            double complex z = 0;
            for (int j = 0; j < 13; ++j)
                if (k0 + j >= 0 && k0 + j <= n[c]) z += sy[c][k0 + j] * h[t & 15][j];
            y += amp * z * cexp(I * 2 * M_PI * (-620e3 + 2e6 * c) / 8e6 * i);
        }
        double ni = noise ? noise() : 0, nq = noise ? noise() : 0;
        int v[2] = {(int)fmin(7, fmax(-8, floor(creal(y) + ni))),
                    (int)fmin(7, fmax(-8, floor(cimag(y) + nq)))};
        iq[i] = (v[0] & 15) << 4 | (v[1] & 15);
    }
}
