#include "color_match.h"
#include "color_ref.h"
#include "color_cal.h"
#include <math.h>

static inline float clamp255(float v) {
    return (v < 0.0f) ? 0.0f : (v > 255.0f) ? 255.0f : v;
}

void rgb_correct(float r, float g, float b, float *rc, float *gc, float *bc) {
#if defined(CCM_ENABLE) && CCM_ENABLE
    *rc = clamp255(CCM[0][0] * r + CCM[0][1] * g + CCM[0][2] * b + CCM[0][3]);
    *gc = clamp255(CCM[1][0] * r + CCM[1][1] * g + CCM[1][2] * b + CCM[1][3]);
    *bc = clamp255(CCM[2][0] * r + CCM[2][1] * g + CCM[2][2] * b + CCM[2][3]);
#else
    *rc = r; *gc = g; *bc = b;
#endif
}

static inline float srgb_to_linear(float c) {
    c /= 255.0f;
    return (c <= 0.04045f) ? (c / 12.92f) : powf((c + 0.055f) / 1.055f, 2.4f);
}

static inline float f_lab(float t) {
    return (t > 0.008856f) ? cbrtf(t) : (7.787f * t + 16.0f / 116.0f);
}

LabColor rgb_to_lab(uint8_t r, uint8_t g, uint8_t b) {
    float rl = srgb_to_linear((float)r);
    float gl = srgb_to_linear((float)g);
    float bl = srgb_to_linear((float)b);
    // sRGB D65
    float X = rl * 0.4124564f + gl * 0.3575761f + bl * 0.1804375f;
    float Y = rl * 0.2126729f + gl * 0.7151522f + bl * 0.0721750f;
    float Z = rl * 0.0193339f + gl * 0.1191920f + bl * 0.9503041f;
    // D65 reference white
    X /= 0.95047f;
    Y /= 1.00000f;
    Z /= 1.08883f;
    float fx = f_lab(X);
    float fy = f_lab(Y);
    float fz = f_lab(Z);
    LabColor lab;
    lab.L = 116.0f * fy - 16.0f;
    lab.a = 500.0f * (fx - fy);
    lab.b = 200.0f * (fy - fz);
    return lab;
}

float delta_e76(LabColor x, LabColor y) {
    float dL = x.L - y.L;
    float da = x.a - y.a;
    float db = x.b - y.b;
    return sqrtf(dL * dL + da * da + db * db);
}

// CIEDE2000 — full formula per Sharma et al. 2005 ("The CIEDE2000 Color-
// Difference Formula: Implementation Notes, Supplementary Test Data, and
// Mathematical Observations"). Constants kL=kC=kH=1. Verified against
// Sharma's reference test pairs (e.g., (50,2.6772,-79.7751) vs
// (50,0,-82.7485) → 2.0425).
static inline float deg_to_rad(float d) { return d * (float)M_PI / 180.0f; }
static inline float rad_to_deg(float r) { return r * 180.0f / (float)M_PI; }

float delta_e2000(LabColor x, LabColor y) {
    const float L1 = x.L, a1 = x.a, b1 = x.b;
    const float L2 = y.L, a2 = y.a, b2 = y.b;

    const float C1 = sqrtf(a1 * a1 + b1 * b1);
    const float C2 = sqrtf(a2 * a2 + b2 * b2);
    const float Cbar = 0.5f * (C1 + C2);

    const float Cbar7 = powf(Cbar, 7.0f);
    const float G = 0.5f * (1.0f - sqrtf(Cbar7 / (Cbar7 + 6103515625.0f)));  // 25^7

    const float a1p = (1.0f + G) * a1;
    const float a2p = (1.0f + G) * a2;
    const float C1p = sqrtf(a1p * a1p + b1 * b1);
    const float C2p = sqrtf(a2p * a2p + b2 * b2);

    auto hue_deg = [](float ap, float bp) -> float {
        if (ap == 0.0f && bp == 0.0f) return 0.0f;
        float h = rad_to_deg(atan2f(bp, ap));
        if (h < 0.0f) h += 360.0f;
        return h;
    };
    const float h1p = hue_deg(a1p, b1);
    const float h2p = hue_deg(a2p, b2);

    const float dLp = L2 - L1;
    const float dCp = C2p - C1p;

    float dhp;
    if (C1p * C2p == 0.0f) {
        dhp = 0.0f;
    } else {
        float diff = h2p - h1p;
        if (diff > 180.0f)       dhp = diff - 360.0f;
        else if (diff < -180.0f) dhp = diff + 360.0f;
        else                     dhp = diff;
    }
    const float dHp = 2.0f * sqrtf(C1p * C2p) * sinf(deg_to_rad(dhp * 0.5f));

    const float Lbarp = 0.5f * (L1 + L2);
    const float Cbarp = 0.5f * (C1p + C2p);

    float Hbarp;
    if (C1p * C2p == 0.0f) {
        Hbarp = h1p + h2p;
    } else {
        const float sum = h1p + h2p;
        if (fabsf(h1p - h2p) <= 180.0f) {
            Hbarp = 0.5f * sum;
        } else {
            Hbarp = (sum < 360.0f) ? 0.5f * (sum + 360.0f) : 0.5f * (sum - 360.0f);
        }
    }

    const float T = 1.0f
                  - 0.17f * cosf(deg_to_rad(Hbarp - 30.0f))
                  + 0.24f * cosf(deg_to_rad(2.0f * Hbarp))
                  + 0.32f * cosf(deg_to_rad(3.0f * Hbarp + 6.0f))
                  - 0.20f * cosf(deg_to_rad(4.0f * Hbarp - 63.0f));

    const float dTheta = 30.0f * expf(-powf((Hbarp - 275.0f) / 25.0f, 2.0f));
    const float Cbarp7 = powf(Cbarp, 7.0f);
    const float Rc = 2.0f * sqrtf(Cbarp7 / (Cbarp7 + 6103515625.0f));
    const float Lm50sq = (Lbarp - 50.0f) * (Lbarp - 50.0f);
    const float SL = 1.0f + (0.015f * Lm50sq) / sqrtf(20.0f + Lm50sq);
    const float SC = 1.0f + 0.045f * Cbarp;
    const float SH = 1.0f + 0.015f * Cbarp * T;
    const float RT = -sinf(deg_to_rad(2.0f * dTheta)) * Rc;

    const float termL = dLp / SL;
    const float termC = dCp / SC;
    const float termH = dHp / SH;

    return sqrtf(termL * termL
                 + termC * termC
                 + termH * termH
                 + RT * termC * termH);
}

MatchResult match_pad(int pad_idx, LabColor measured) {
    MatchResult best = { -1, "?", 1e9f, 1e9f };
    if (pad_idx < 0 || pad_idx >= N_PADS_REF) return best;
    const PadRef &p = PAD_REFS[pad_idx];
    float second_best = 1e9f;
    for (int i = 0; i < p.n_levels; i++) {
        LabColor ref = { p.levels[i].L, p.levels[i].a, p.levels[i].b };
        float d = delta_e2000(measured, ref);
        if (d < best.delta_e) {
            second_best = best.delta_e;
            best.delta_e = d;
            best.level_idx = i;
            best.level_label = p.levels[i].label;
        } else if (d < second_best) {
            second_best = d;
        }
    }
    best.delta_e_runner_up = second_best;
    return best;
}
