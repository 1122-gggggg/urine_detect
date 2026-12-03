#pragma once
#include <stdint.h>
#include "roi_config.h"

// Reaction-time gating.
//
// Urine reagent pads only give a meaningful color at a specific time after
// dipping. PAD_REACTION_SEC (roi_config.h) is the manufacturer-specified read
// time per pad. Reading too early = color hasn't developed; too late = it has
// over-developed (especially LEU / GLU). Either way the level call is wrong.
//
// This module is a thin state machine wrapped around millis():
//   IDLE     -> nothing happening
//   READING  -> user triggered "dip start"; some pads still pending or in-window
//   DONE     -> every pad has passed its window; result is final
//
// Per-pad state is queried with pad_window_state() so the UI can show:
//   PENDING   — too early, keep waiting
//   IN_WINDOW — read NOW; this is the call we trust
//   EXPIRED   — missed the window; show stale flag
//
// Caller pattern (in the .ino):
//   if (button_pressed) reaction_window_start(millis());
//   ...
//   PadWindowState ws = pad_window_state(i, millis());
//   if (ws == PWS_IN_WINDOW) { ... commit reading ... }

// Tolerance around the manufacturer's read time. ±15s is the de-facto industry
// convention for visual reading; we use it as the trustable window.
constexpr uint16_t READ_TOLERANCE_SEC = 15;

// After the last pad's window closes, give the user a few more seconds to grab
// the result before flipping to DONE. Keeps the UI from blanking immediately.
constexpr uint16_t DONE_GRACE_SEC     = 5;

enum ReactionState : uint8_t {
    RXN_IDLE    = 0,
    RXN_READING = 1,
    RXN_DONE    = 2,
};

enum PadWindowState : uint8_t {
    PWS_PENDING   = 0,  // before [reaction_sec - tol]
    PWS_IN_WINDOW = 1,  // inside [reaction_sec - tol, reaction_sec + tol]
    PWS_EXPIRED   = 2,  // after  [reaction_sec + tol]
    PWS_IDLE      = 3,  // no dip triggered yet
};

// Begin the timer. Pass the millis() at which the strip was dipped.
void reaction_window_start(uint32_t dip_millis);

// Cancel / reset to IDLE. Useful for "redo" or after user removes strip.
void reaction_window_reset();

// Global state given the current millis().
ReactionState reaction_state(uint32_t now_ms);

// Per-pad window state given the current millis(). pad_idx in [0, N_PADS).
PadWindowState pad_window_state(int pad_idx, uint32_t now_ms);

// Seconds since dip (0 if IDLE). Useful for UI countdown / progress bar.
uint32_t seconds_since_dip(uint32_t now_ms);

// Seconds until pad enters / exits its window. Returns 0 if already past that
// boundary. Useful for "next reading in X s" UI hints.
uint32_t seconds_until_pad_window_open(int pad_idx, uint32_t now_ms);
uint32_t seconds_until_pad_window_close(int pad_idx, uint32_t now_ms);

// Seconds until the pad reaches its exact manufacturer reaction time (the
// instant the timed scanner commits it). 0 once that time has passed. This is
// the countdown the UI shows during a timed session — it lands on the actual
// read moment, not on the ±tolerance window edge.
uint32_t seconds_until_pad_read(int pad_idx, uint32_t now_ms);
