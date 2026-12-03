#pragma once
#include <stdint.h>

// Frame is captured at VGA (640x480) from CHANNEL 0.
// Strip orientation is selectable: pads vary along X (horizontal) or Y (vertical).
// Tune knobs after a preview capture (tools/capture_jpeg.py --preview).

#define FRAME_W 640
#define FRAME_H 480

#define N_PADS 10

// 0 = horizontal strip (pads run left-to-right, STRIP_*_START is the x of pad 0)
// 1 = vertical   strip (pads run top-to-bottom, STRIP_*_START is the y of pad 0)
#define STRIP_ORIENTATION 0

// First-pad center along the strip's long axis.
// Re-framed from tools/strip.jpg (2026-06-05) via frame_roi.py: strip laid
// horizontal and centered; pad row spans x≈162..495, y≈285.
#define STRIP_AXIS_START  162
// Distance between adjacent pad centers along the strip's long axis.
#define PAD_PITCH         37
// Pad center along the perpendicular axis (the "across-strip" pixel).
#define STRIP_CROSS       285
// ROI half extents (pixels). Keep <= half the pad size to stay inside the pad.
// Sampling window is 24x28 px per pad at this framing; 13 px gap between
// adjacent boxes (pitch 37 - 2*half_w 12) avoids cross-pad bleed.
#define PAD_HALF_W        12
#define PAD_HALF_H        14

typedef struct {
    int16_t x0;
    int16_t y0;
    int16_t x1;  // exclusive
    int16_t y1;  // exclusive
} RoiRect;

#if STRIP_ORIENTATION == 0
// Horizontal: x advances with pad index, y fixed at STRIP_CROSS.
#define _PAD_ROI(i) {                                         \
    (int16_t)(STRIP_AXIS_START + (i) * PAD_PITCH - PAD_HALF_W), \
    (int16_t)(STRIP_CROSS - PAD_HALF_H),                      \
    (int16_t)(STRIP_AXIS_START + (i) * PAD_PITCH + PAD_HALF_W), \
    (int16_t)(STRIP_CROSS + PAD_HALF_H)                       \
}
#else
// Vertical: y advances with pad index, x fixed at STRIP_CROSS.
#define _PAD_ROI(i) {                                         \
    (int16_t)(STRIP_CROSS - PAD_HALF_W),                      \
    (int16_t)(STRIP_AXIS_START + (i) * PAD_PITCH - PAD_HALF_H), \
    (int16_t)(STRIP_CROSS + PAD_HALF_W),                      \
    (int16_t)(STRIP_AXIS_START + (i) * PAD_PITCH + PAD_HALF_H)  \
}
#endif

static const RoiRect ROIS[N_PADS] = {
    _PAD_ROI(0), _PAD_ROI(1), _PAD_ROI(2), _PAD_ROI(3), _PAD_ROI(4),
    _PAD_ROI(5), _PAD_ROI(6), _PAD_ROI(7), _PAD_ROI(8), _PAD_ROI(9)
};

// Order must match physical strip layout from FIRST pad to LAST pad as the
// camera sees it. Reverse the array (or flip strip orientation) if mismatched.
static const char *const PAD_NAMES[N_PADS] = {
    "LEU",  // Leukocytes
    "NIT",  // Nitrite
    "URO",  // Urobilinogen
    "PRO",  // Protein
    "pH",   // pH
    "BLD",  // Blood
    "SG",   // Specific Gravity
    "KET",  // Ketones
    "BIL",  // Bilirubin
    "GLU"   // Glucose
};

// Manufacturer-specified read window per pad, in seconds after dipping the
// strip. Source: ASK Uritest 10A (東耀十項尿液試紙, 衛署醫器製字 001801) chart.
// Reading a pad before or long after its window invalidates the level result
// regardless of how good the color match is. Used by Step 1.4 (reaction-time
// gating) to flag/skip pads that are outside their window.
static const uint16_t PAD_REACTION_SEC[N_PADS] = {
    120,  // LEU
     60,  // NIT
     60,  // URO
     60,  // PRO
     60,  // pH
     60,  // BLD
     45,  // SG
     40,  // KET
     30,  // BIL
     30,  // GLU
};
