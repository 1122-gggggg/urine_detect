#include "stability.h"
#include <math.h>

static inline bool frame_present(float r, float g, float b) {
    return !isnan(r) && !isnan(g) && !isnan(b);
}

PadReading compute_pad_reading(const float *frames_r,
                               const float *frames_g,
                               const float *frames_b,
                               int n_frames,
                               int pad_idx) {
    PadReading rd = {};
    rd.severity      = SEV_UNKNOWN;
    rd.clinical_text = "";
    rd.match.level_idx        = -1;
    rd.match.level_label      = "?";
    rd.match.delta_e          = 1e9f;
    rd.match.delta_e_runner_up = 1e9f;

    // Pass 1: per-frame Lab and accept-mask. We pre-compute Lab once because
    // we both need (a) σL for the gate and (b) trim-mean RGB for the final
    // match — but the trim decision is on L, so Lab is the natural domain.
    float L_buf[32];   // assume N_FRAMES <= 32; the .ino allocates 8
    bool  keep[32];
    int n_present = 0;
    if (n_frames > 32) n_frames = 32;
    for (int f = 0; f < n_frames; f++) {
        if (!frame_present(frames_r[f], frames_g[f], frames_b[f])) {
            keep[f] = false;
            continue;
        }
        const LabColor lab = rgb_to_lab(
            (uint8_t)(frames_r[f] + 0.5f),
            (uint8_t)(frames_g[f] + 0.5f),
            (uint8_t)(frames_b[f] + 0.5f));
        L_buf[f] = lab.L;
        keep[f] = true;
        n_present++;
    }

    if (n_present < MIN_VALID_FRAMES) {
        rd.valid = (n_present > 0);
        rd.frames_used    = n_present;
        rd.frames_dropped = n_frames - n_present;
        return rd;
    }

    // Mean & σ of L over present frames.
    float meanL = 0.0f;
    for (int f = 0; f < n_frames; f++) if (keep[f]) meanL += L_buf[f];
    meanL /= (float)n_present;

    float ssL = 0.0f;
    for (int f = 0; f < n_frames; f++) {
        if (!keep[f]) continue;
        const float d = L_buf[f] - meanL;
        ssL += d * d;
    }
    const float sigL_all = (n_present > 1) ? sqrtf(ssL / (n_present - 1)) : 0.0f;

    // Trim: drop frames more than 2σ from mean L. Only trim when we have
    // enough frames to keep MIN_VALID_FRAMES after trimming.
    if (sigL_all > 0.0f && n_present > MIN_VALID_FRAMES) {
        const float lo = meanL - 2.0f * sigL_all;
        const float hi = meanL + 2.0f * sigL_all;
        int kept = n_present;
        for (int f = 0; f < n_frames; f++) {
            if (!keep[f]) continue;
            if (L_buf[f] < lo || L_buf[f] > hi) {
                if (kept > MIN_VALID_FRAMES) {  // never trim below floor
                    keep[f] = false;
                    kept--;
                }
            }
        }
    }

    // Recompute on kept set.
    float sumR = 0, sumG = 0, sumB = 0;
    int   kept_n = 0;
    for (int f = 0; f < n_frames; f++) {
        if (!keep[f]) continue;
        sumR += frames_r[f];
        sumG += frames_g[f];
        sumB += frames_b[f];
        kept_n++;
    }
    if (kept_n == 0) {
        // Shouldn't happen given MIN_VALID_FRAMES floor, but guard anyway.
        rd.valid = false;
        rd.frames_used = 0;
        rd.frames_dropped = n_frames;
        return rd;
    }

    const float invN = 1.0f / (float)kept_n;
    // Apply affine camera->true CCM on the trim-mean RGB, then store the
    // corrected value (it is what gets matched against color_ref.h, which is
    // in the same true-sRGB space). Trim/σ above used raw L, which is fine —
    // an affine map preserves the relative ordering the trim depends on.
    float rc, gc, bc;
    rgb_correct(sumR * invN, sumG * invN, sumB * invN, &rc, &gc, &bc);
    rd.r = (uint8_t)(rc + 0.5f);
    rd.g = (uint8_t)(gc + 0.5f);
    rd.b = (uint8_t)(bc + 0.5f);
    rd.lab = rgb_to_lab(rd.r, rd.g, rd.b);

    // σL on kept set (often smaller than σL_all after trimming).
    float kMeanL = 0.0f;
    for (int f = 0; f < n_frames; f++) if (keep[f]) kMeanL += L_buf[f];
    kMeanL *= invN;
    float kSsL = 0.0f;
    for (int f = 0; f < n_frames; f++) {
        if (!keep[f]) continue;
        const float d = L_buf[f] - kMeanL;
        kSsL += d * d;
    }
    rd.sigma_L = (kept_n > 1) ? sqrtf(kSsL / (kept_n - 1)) : 0.0f;

    rd.valid          = true;
    rd.frames_used    = kept_n;
    rd.frames_dropped = n_frames - kept_n;
    rd.match          = match_pad(pad_idx, rd.lab);
    rd.stable         = (rd.sigma_L <= STABILITY_SIGMA_L_MAX);

    const float gap = rd.match.delta_e_runner_up - rd.match.delta_e;
    rd.confident     = (gap >= AMBIGUITY_GAP_MIN);

    return rd;
}
