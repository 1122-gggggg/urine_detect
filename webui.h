#pragma once
#include "scan_result.h"
#include "reaction_window.h"

// Tiny HTTP server that serves the per-scan result as a phone-screen HTML page
// and a JSON API. Runs on the AMB82-Mini's built-in WiFi.
//
// Two routes:
//   GET /            -> HTML page (UTF-8, 繁中), polls /api/result every 2s
//   GET /api/result  -> JSON snapshot of latest ScanResult + reaction state
//   POST /api/dip    -> start the reaction-time timer (button replacement)
//   POST /api/reset  -> cancel/reset the reaction-time timer
//
// The .ino owns the ScanResult and pushes updates via webui_set_result(). The
// HTTP server reads that snapshot under no lock — single-core, single-threaded
// loop(), so it's safe as long as set/serve happen from the same task.

// Bring up WiFi and start the HTTP server on port 80.
//   ap_mode=false: join an existing network (STA). Returns true on IP within ~15s.
//   ap_mode=true : create a hotspot the phone/PC connects to directly (no router,
//                  no 2.4G/same-subnet worries). password must be >= 8 chars.
// Prints status over Serial either way.
bool webui_begin(const char *ssid, const char *password, bool ap_mode);

// Hand the freshest result to the UI. Pointer must remain valid until the
// next call (the .ino's static ScanResult satisfies this).
void webui_set_result(const ScanResult *result);

// Push the live ROI auto-align offset so the /api/rois overlay matches what the
// scanner actually sampled. locked=true means the offset was committed for the
// scan (drawn into the overlay); false means ROIs render at their base position.
void webui_set_roi_offset(int dx, int dy, bool locked);

// Poll the HTTP server. Call from loop() — non-blocking. Returns true if a
// /api/dip was just received (caller should trigger reaction_window_start()).
// dip_or_reset_out: 0 = none, 1 = dip, 2 = reset.
void webui_loop(int *dip_or_reset_out);

// Print the assigned IP / URL to Serial. Call after webui_begin() succeeds.
void webui_print_url();
