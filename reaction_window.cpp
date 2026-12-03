#include "reaction_window.h"

// Module-local state. Single strip, single timer — no re-entrancy.
static uint32_t g_dip_ms      = 0;
static bool     g_dip_armed   = false;

static inline uint32_t elapsed_ms(uint32_t now_ms) {
    // millis() wraps after ~49 days; subtraction with uint32_t handles wrap
    // correctly (modular arithmetic) so we don't need an explicit guard.
    return now_ms - g_dip_ms;
}

// Time horizon (seconds) after which every pad's window has closed plus the
// grace period. Used to flip RXN_READING -> RXN_DONE.
static uint16_t latest_pad_close_sec() {
    uint16_t latest = 0;
    for (int i = 0; i < N_PADS; i++) {
        const uint16_t close_at = PAD_REACTION_SEC[i] + READ_TOLERANCE_SEC;
        if (close_at > latest) latest = close_at;
    }
    return latest + DONE_GRACE_SEC;
}

void reaction_window_start(uint32_t dip_millis) {
    g_dip_ms    = dip_millis;
    g_dip_armed = true;
}

void reaction_window_reset() {
    g_dip_ms    = 0;
    g_dip_armed = false;
}

ReactionState reaction_state(uint32_t now_ms) {
    if (!g_dip_armed) return RXN_IDLE;
    const uint32_t sec = elapsed_ms(now_ms) / 1000;
    return (sec >= latest_pad_close_sec()) ? RXN_DONE : RXN_READING;
}

PadWindowState pad_window_state(int pad_idx, uint32_t now_ms) {
    if (!g_dip_armed)                       return PWS_IDLE;
    if (pad_idx < 0 || pad_idx >= N_PADS)   return PWS_IDLE;

    const uint32_t sec     = elapsed_ms(now_ms) / 1000;
    const uint16_t target  = PAD_REACTION_SEC[pad_idx];
    // Saturating subtraction — pads with reaction time < tolerance (none today,
    // but cheap insurance) would otherwise underflow uint16_t.
    const uint16_t open_at  = (target > READ_TOLERANCE_SEC)
                              ? (target - READ_TOLERANCE_SEC) : 0;
    const uint16_t close_at = target + READ_TOLERANCE_SEC;

    if (sec < open_at)  return PWS_PENDING;
    if (sec > close_at) return PWS_EXPIRED;
    return PWS_IN_WINDOW;
}

uint32_t seconds_since_dip(uint32_t now_ms) {
    if (!g_dip_armed) return 0;
    return elapsed_ms(now_ms) / 1000;
}

uint32_t seconds_until_pad_window_open(int pad_idx, uint32_t now_ms) {
    if (!g_dip_armed || pad_idx < 0 || pad_idx >= N_PADS) return 0;
    const uint32_t sec    = elapsed_ms(now_ms) / 1000;
    const uint16_t target = PAD_REACTION_SEC[pad_idx];
    const uint16_t open_at = (target > READ_TOLERANCE_SEC)
                             ? (target - READ_TOLERANCE_SEC) : 0;
    return (sec >= open_at) ? 0 : (open_at - sec);
}

uint32_t seconds_until_pad_window_close(int pad_idx, uint32_t now_ms) {
    if (!g_dip_armed || pad_idx < 0 || pad_idx >= N_PADS) return 0;
    const uint32_t sec      = elapsed_ms(now_ms) / 1000;
    const uint16_t close_at = PAD_REACTION_SEC[pad_idx] + READ_TOLERANCE_SEC;
    return (sec >= close_at) ? 0 : (close_at - sec);
}

uint32_t seconds_until_pad_read(int pad_idx, uint32_t now_ms) {
    if (!g_dip_armed || pad_idx < 0 || pad_idx >= N_PADS) return 0;
    const uint32_t sec    = elapsed_ms(now_ms) / 1000;
    const uint16_t target = PAD_REACTION_SEC[pad_idx];
    return (sec >= target) ? 0 : (target - sec);
}
