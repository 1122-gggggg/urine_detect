#pragma once
#include "scan_result.h"

// Map a (pad, matched level) into a severity bucket + 繁中 clinical line.
//
// Severity drives the WiFi UI color (green/amber/red) and is also written into
// PadReading::severity. clinical_text is the one-line 繁中 description the UI
// shows under the pad name; never returns NULL.
//
// Call this AFTER compute_pad_reading() — it reads rd.match.level_idx and the
// flags (stable/confident/valid) so it can downgrade severity when the reading
// is shaky.

void interpret_pad(PadReading &rd, int pad_idx);

// One-line 繁中 disclaimer shown at the top of the WiFi UI and Serial output.
// Module-static const char*; do not free.
const char *clinical_disclaimer_zh();
