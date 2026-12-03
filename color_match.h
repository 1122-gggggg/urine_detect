#pragma once
#include <stdint.h>

struct LabColor {
    float L;
    float a;
    float b;
};

struct MatchResult {
    int level_idx;            // index into pad's level list
    const char *level_label;  // human-readable level (e.g., "Neg", "+", "100 mg/dL")
    float delta_e;            // distance to matched reference (CIEDE2000 by default)
    float delta_e_runner_up;  // distance to the SECOND-best level — small gap = ambiguous
};

LabColor rgb_to_lab(uint8_t r, uint8_t g, uint8_t b);

// Apply the affine camera->true color-correction matrix (color_cal.h) to a
// measured RGB. Inputs/outputs are float for precision; outputs clamped 0..255.
// No-op passthrough when CCM_ENABLE is 0 or color_cal.h is absent.
void     rgb_correct(float r, float g, float b, float *rc, float *gc, float *bc);

float    delta_e76(LabColor x, LabColor y);
// CIEDE2000. Slower than ΔE76 but matches human perception of color difference
// much better around chroma/hue boundaries — important for our blue-green
// (PRO/pH) and yellow-orange (GLU/BIL) pads where ΔE76 routinely picks the
// wrong neighbor by 1-2 levels under non-D65 lighting.
float    delta_e2000(LabColor x, LabColor y);

// Match an averaged Lab against the reference table for pad index 0..N_PADS-1.
// Uses CIEDE2000 internally.
MatchResult match_pad(int pad_idx, LabColor measured);
