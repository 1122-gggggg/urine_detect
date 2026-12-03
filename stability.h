#pragma once
#include "scan_result.h"

// Compute one pad's reading from N raw per-frame RGB means.
//
// Pipeline per pad:
//   1. Drop NaN frames (ROI was empty in that frame).
//   2. Compute mean & σ of L across surviving frames.
//   3. Trim frames whose L falls outside mean ± 2σ.
//      (One-pass trim — multi-pass yields diminishing returns at N≤16 and
//      costs MCU cycles we don't have on AmebaPro2.)
//   4. Recompute trim-mean RGB → Lab on the kept frames.
//   5. Run match_pad() with CIEDE2000.
//   6. Set stable=(σL ≤ STABILITY_SIGMA_L_MAX) and confident=(runner_up - best
//      ≥ AMBIGUITY_GAP_MIN).
//
// The function does NOT populate severity / clinical_text — interpret.cpp owns
// those. The caller invokes interpret_pad(reading, pad_idx) after this.
//
// frames_r/g/b are [N_FRAMES] arrays of per-frame means (NaN = no pixels in
// that frame for this ROI).
PadReading compute_pad_reading(const float *frames_r,
                               const float *frames_g,
                               const float *frames_b,
                               int n_frames,
                               int pad_idx);
