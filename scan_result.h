#pragma once
#include <stdint.h>
#include "color_match.h"
#include "roi_config.h"

// Severity buckets used by interpret.cpp and surfaced in the WiFi UI.
// Order matters — UI color-codes by enum value (0 green, 1 amber, 2 red).
enum Severity : uint8_t {
    SEV_UNKNOWN  = 0,
    SEV_NORMAL   = 1,
    SEV_CAUTION  = 2,
    SEV_ABNORMAL = 3,
};

// Per-pad reading after the multi-frame trim-mean + σL gate + CIEDE2000 match.
struct PadReading {
    bool        valid;             // ROI saw pixels in >= MIN_VALID_FRAMES frames
    uint8_t     r, g, b;           // trim-mean RGB across kept frames
    LabColor    lab;               // Lab of (r,g,b)
    float       sigma_L;           // σ of L across kept frames; jitter indicator
    int         frames_used;       // kept after outlier rejection
    int         frames_dropped;    // rejected by ±2σ trim
    bool        stable;            // sigma_L below STABILITY_SIGMA_L_MAX
    bool        confident;         // runner-up ΔE gap big enough vs best
    MatchResult match;             // CIEDE2000-matched level
    Severity    severity;          // populated by interpret.cpp
    const char *clinical_text;     // 繁中 一行 description; never NULL
    const char *cause_text;        // 繁中 病因/差別診斷一行; never NULL
};

struct ScanResult {
    uint32_t   timestamp_ms;       // millis() at end of scan
    int        frames_captured;    // raw camera frames in this scan
    bool       session_active;     // a timed read session is in progress
    bool       pad_committed[N_PADS]; // pad i holds its final timed reading
    PadReading pads[N_PADS];
};

// Stability thresholds. Tuned conservatively — easier to relax than to
// retroactively distrust a "confident" reading that was actually noise.
//   STABILITY_SIGMA_L_MAX: per-pad σL ceiling. >2 typically means the camera
//     moved or auto-exposure is still hunting. Pads above this print but get
//     stable=false; the UI grays them out.
//   AMBIGUITY_GAP_MIN: how much closer the best level must be vs the second
//     best (in ΔE2000 units) to call the match "confident". Adjacent reagent
//     levels on a strip typically sit ~5-8 units apart in ΔE2000, so 1.5
//     is a reasonable floor — below that, picking either neighbor is plausible.
//   MIN_VALID_FRAMES: lower bound on frames that must survive trim+ROI check.
//     Below this we don't bother computing σL meaningfully.
constexpr float STABILITY_SIGMA_L_MAX = 2.0f;
constexpr float AMBIGUITY_GAP_MIN     = 1.5f;
constexpr int   MIN_VALID_FRAMES      = 4;
