#include "roi_align.h"
#include <Arduino.h>
#include <stdlib.h>

// When true, finalize() prints nothing (idle live-snap loop sets this).
static bool s_quiet = false;
void roi_align_set_quiet(bool quiet) { s_quiet = quiet; }

// 1-D accumulators. We collect along the strip's cross axis (perpendicular to
// pad order) for the strip-center search, and along the long axis for the
// pad-0 / pad-N anchor search.
//
// FRAME_W=640, FRAME_H=480 -> 1120 ints + 1120 shorts ≈ 6.7 KB. AmebaPro2 has
// ~256 KB RAM; this is fine. uint32 to avoid overflow when summing 480 px
// at ~255 max each (max ≈ 122k per cell).
#if STRIP_ORIENTATION == 0
// Horizontal strip: cross axis = Y, long axis = X.
static uint32_t s_cross_luma[FRAME_H];   // sum of luma per row
static uint32_t s_cross_count[FRAME_H];  // pixels seen per row
static uint16_t s_long_chroma[FRAME_W];  // max(|R-G|,|G-B|,|R-B|) max-pooled per col
#else
static uint32_t s_cross_luma[FRAME_W];
static uint32_t s_cross_count[FRAME_W];
static uint16_t s_long_chroma[FRAME_H];
#endif

void roi_align_reset_frame() {
    for (int i = 0; i < (int)(sizeof(s_cross_luma) / sizeof(s_cross_luma[0])); i++) {
        s_cross_luma[i]  = 0;
        s_cross_count[i] = 0;
    }
    for (int i = 0; i < (int)(sizeof(s_long_chroma) / sizeof(s_long_chroma[0])); i++) {
        s_long_chroma[i] = 0;
    }
}

void roi_align_observe(int x, int y, uint8_t r, uint8_t g, uint8_t b) {
    if (x < 0 || x >= FRAME_W || y < 0 || y >= FRAME_H) return;

    // Rec.601 luma (cheap, no float).
    const uint16_t luma = (uint16_t)((77u * r + 150u * g + 29u * b) >> 8);

    // Chroma proxy: max pairwise channel diff. White (strip body) ~ 0,
    // colored pads (reagents) tens of units. Cheap, no atan2.
    int dRG = (int)r - (int)g; if (dRG < 0) dRG = -dRG;
    int dGB = (int)g - (int)b; if (dGB < 0) dGB = -dGB;
    int dRB = (int)r - (int)b; if (dRB < 0) dRB = -dRB;
    int chroma = dRG; if (dGB > chroma) chroma = dGB; if (dRB > chroma) chroma = dRB;

#if STRIP_ORIENTATION == 0
    s_cross_luma[y]  += luma;
    s_cross_count[y] += 1;
    if ((uint16_t)chroma > s_long_chroma[x]) s_long_chroma[x] = (uint16_t)chroma;
#else
    s_cross_luma[x]  += luma;
    s_cross_count[x] += 1;
    if ((uint16_t)chroma > s_long_chroma[y]) s_long_chroma[y] = (uint16_t)chroma;
#endif
}

// Search the cross-axis luma profile for the strip band. Returns the center
// pixel (in cross-axis coords) or -1 if no confident band is found.
//
// Heuristic: the strip is the contiguous run of rows whose mean luma exceeds
// (background_mean + 30). Background mean is estimated from the dim half.
static int find_strip_cross_center() {
#if STRIP_ORIENTATION == 0
    const int N = FRAME_H;
#else
    const int N = FRAME_W;
#endif

    // Per-row mean luma; 0 where no pixels observed (out-of-tile rows are 0).
    static uint8_t mean[FRAME_H > FRAME_W ? FRAME_H : FRAME_W];
    int n_observed = 0;
    uint32_t total = 0;
    for (int i = 0; i < N; i++) {
        if (s_cross_count[i] == 0) { mean[i] = 0; continue; }
        mean[i] = (uint8_t)(s_cross_luma[i] / s_cross_count[i]);
        total += mean[i];
        n_observed++;
    }
    if (n_observed == 0) return -1;

    const uint8_t bg_mean = (uint8_t)(total / n_observed);
    const uint8_t thresh  = (bg_mean + 30 > 255) ? 255 : (uint8_t)(bg_mean + 30);

    // Find longest run above threshold.
    int best_start = -1, best_len = 0;
    int cur_start = -1, cur_len = 0;
    for (int i = 0; i < N; i++) {
        if (mean[i] >= thresh) {
            if (cur_len == 0) cur_start = i;
            cur_len++;
            if (cur_len > best_len) { best_len = cur_len; best_start = cur_start; }
        } else {
            cur_len = 0;
        }
    }
    // Require the band to be at least ~PAD_HALF wide on the cross axis.
    if (best_len < 8 || best_start < 0) return -1;
    return best_start + best_len / 2;
}

// Comb-fit the 10 evenly-spaced pad centers onto the long-axis chroma profile.
// Returns pad-0's center (long-axis coord), or -1 if no confident fit.
//
// The 10 pads sit PAD_PITCH apart, so a rigid 10-tooth comb (pitch fixed by the
// dark-box geometry) only has one free parameter: the start offset. We slide it
// ±SEARCH px around the calibrated STRIP_AXIS_START and pick the offset whose
// teeth land on the most chroma. Summing over all 10 teeth makes the fit robust
// to a few near-white (Neg) pads — the colored pads dominate the score and pin
// the comb, where the old "first chromatic column" heuristic would lock onto a
// noisy pad-0 or a stray reflection. Pitch is assumed fixed (true in the box);
// add a pitch search here if the framing ever drifts in scale.
static int find_comb_long_start() {
#if STRIP_ORIENTATION == 0
    const int N = FRAME_W;
#else
    const int N = FRAME_H;
#endif
    const int      SEARCH       = 40;  // ± px around the calibrated start
    const uint16_t CHROMA_FLOOR = 8;   // min mean tooth chroma to trust the fit

    long best_score = -1;
    int  best_start = STRIP_AXIS_START;
    for (int start = STRIP_AXIS_START - SEARCH; start <= STRIP_AXIS_START + SEARCH; start++) {
        const int last = start + (N_PADS - 1) * PAD_PITCH;
        if (start < 0 || last >= N) continue;
        long score = 0;
        for (int i = 0; i < N_PADS; i++) {
            const int cx = start + i * PAD_PITCH;
            // ±1 px max-pool absorbs sub-pixel pad-center quantization.
            uint16_t v = s_long_chroma[cx];
            if (cx - 1 >= 0 && s_long_chroma[cx - 1] > v) v = s_long_chroma[cx - 1];
            if (cx + 1 <  N && s_long_chroma[cx + 1] > v) v = s_long_chroma[cx + 1];
            score += v;
        }
        if (score > best_score) { best_score = score; best_start = start; }
    }
    if (best_score < (long)CHROMA_FLOOR * N_PADS) return -1;
    return best_start;
}

bool roi_align_finalize(int *dx_out, int *dy_out) {
    if (dx_out) *dx_out = 0;
    if (dy_out) *dy_out = 0;

    const int cross_center = find_strip_cross_center();
    const int comb_start   = find_comb_long_start();

    if (cross_center < 0 || comb_start < 0) {
        if (!s_quiet) Serial.println(F("[roi_align] fallback: strip not confidently detected"));
        return false;
    }

#if STRIP_ORIENTATION == 0
    const int dx = comb_start   - STRIP_AXIS_START;
    const int dy = cross_center - STRIP_CROSS;
#else
    const int dx = cross_center - STRIP_CROSS;
    const int dy = comb_start   - STRIP_AXIS_START;
#endif

    // Reject implausibly large offsets — likely a misdetection. >40 px means
    // the strip is way out of position; trust the fixed ROIs instead and ask
    // the user to re-seat.
    if (abs(dx) > 40 || abs(dy) > 40) {
        if (!s_quiet) {
            Serial.print(F("[roi_align] fallback: implausible offset dx="));
            Serial.print(dx); Serial.print(F(" dy=")); Serial.println(dy);
        }
        return false;
    }

    if (!s_quiet) {
        Serial.print(F("[roi_align] offset dx="));
        Serial.print(dx); Serial.print(F(" dy=")); Serial.println(dy);
    }
    if (dx_out) *dx_out = dx;
    if (dy_out) *dy_out = dy;
    return true;
}
