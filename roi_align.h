#pragma once
#include <stdint.h>
#include "roi_config.h"

// One-shot ROI auto-alignment.
//
// The fixed ROIs in roi_config.h are calibrated for a specific strip position
// in the dark box. If the strip shifts ±10–20 px (user dropped it slightly
// off-axis), every pad reading is contaminated. This module estimates a
// translation offset (dx, dy) to apply on top of ROIS[] before sampling.
//
// Pipeline (single frame, called from the JPEG decode callback per pixel):
//   1. roi_align_reset_frame()  — call once before decoding starts.
//   2. roi_align_observe(x,y,r,g,b) — call once per decoded pixel.
//   3. roi_align_finalize(dx_out, dy_out) — call after decode ends.
//      Returns true if a confident strip detection was made and fills
//      *dx_out / *dy_out. Returns false on fallback (caller uses zero offset).
//
// Strategy is intentionally cheap (1-D luma + chroma profiles, no 2-D
// scanning, no allocation): the strip body is much brighter than the dark-box
// background, and the chemistry pads are the only chromatic regions. Find the
// peak of the cross-axis luma profile = strip cross-axis center; find the
// first/last chromatic column along the long axis = pad 0 / pad N-1 centers.
//
// This is a STUB. It handles "strip is roughly in the expected place but
// translated a few pixels." It does NOT handle rotation, scale, or perspective
// — those need a full corner-detect pass and aren't worth the MCU cycles until
// the dark box geometry actually drifts in practice.

void roi_align_reset_frame();
void roi_align_observe(int x, int y, uint8_t r, uint8_t g, uint8_t b);
bool roi_align_finalize(int *dx_out, int *dy_out);

// Silence the per-call Serial diagnostics. The idle live-snap loop runs
// roi_align ~every 1.5 s and would otherwise flood the log; explicit scans
// leave this off so a real alignment still reports its offset.
void roi_align_set_quiet(bool quiet);

// Helper: apply offset to a fixed ROI from ROIS[].
static inline RoiRect roi_offset(RoiRect base, int dx, int dy) {
    base.x0 += dx; base.x1 += dx;
    base.y0 += dy; base.y1 += dy;
    return base;
}
