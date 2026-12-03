// AMB82-Mini Urine Test Strip Reader
//
// Pipeline per scan:
//   1. Capture N_FRAMES VGA JPEGs from the on-board camera.
//   2. Decode each JPEG via JPEGDEC; accumulate per-pad RGB sums + per-frame
//      means; also feed every pixel into roi_align to estimate a (dx,dy)
//      translation that compensates for strip mis-seating.
//   3. Per pad: trim-mean RGB across frames after ±2σ on L (stability.cpp),
//      convert to Lab, CIEDE2000 match against color_ref.h (color_match.cpp),
//      annotate with severity + 繁中 text (interpret.cpp).
//   4. Gate display by reaction-time window (reaction_window.cpp).
//   5. Serve the result over WiFi as HTML + JSON (webui.cpp); also Serial.
//
// Required Arduino libraries (Library Manager):
//   - JPEGDEC by Larry Bank
//   - WiFi (bundled with AmebaPro2 board package)
//
// Build target: AMB82-Mini (AmebaPro2 Arduino board package).
//
// Local config: copy wifi_credentials.h.example -> wifi_credentials.h and fill
// in your WiFi. The .h is .gitignored.

#include "VideoStream.h"
#include "RTSP.h"
#include "StreamIO.h"
#include "VideoStreamOverlay.h"
#include <WiFi.h>
#include <JPEGDEC.h>
#include <math.h>

#include "roi_config.h"
#include "color_match.h"
#include "scan_result.h"
#include "stability.h"
#include "reaction_window.h"
#include "interpret.h"
#include "webui.h"
#include "roi_align.h"
#include "wifi_credentials.h"

// Camera.getImage() is a SNAPSHOT call, not "grab latest frame from any channel".
// On AmebaPro2 only the snapshot-capable channel returns; a pure stream channel
// (Arduino ch2 = JPEG->MJPEG/RTSP stream) never fires the snapshot callback, so
// getImage(2) blocks forever and wedges the single-threaded loop(). Confirmed:
// it blocks with RTSP on AND with RTSP fully off — channel 2 is the cause, not
// contention. Fix: run JPEG analysis on channel 0 (the snapshot path) with the
// 4th VideoSetting arg = 1 (full-frame snapshot).
//
// ENABLE_RTSP 0 keeps ch0 as a plain VIDEO_JPEG snapshot+MJPEG channel: getImage
// works for analysis, and the web /frame.jpg live view polls the same ch0 JPEG.
// To restore smooth H264 RTSP live view *and* keep getImage, set ENABLE_RTSP 1
// and change g_config to VIDEO_H264_JPEG (composite: one ch0 streams H264 and
// still answers snapshots) — and move the ROI aim boxes to the web/viewer side
// so they don't burn into the analysis snapshot.
// Channel layout proven by the AMB82_Test reference sketch on this exact board:
// ch0 = H264 -> RTSP (own RTOS task, never blocked by loop()); ch2 = VGA JPEG ->
// getImage for analysis. RTSP gives a rock-solid live view for camera alignment
// and is the capture source for tools/capture_chart.py (OpenCV reads the rtsp://
// URL). The old "JPEG on ch0 + /frame.jpg polled in loop()" path wedged whenever
// loop() stalled (ping ok, HTTP/serial dead); RTSP sidesteps that entirely.
#define ENABLE_RTSP          1
#define RTSP_CHANNEL         0
#define JPEG_CHANNEL         2
// ROI boxes burned onto the H264 channel via OSD. OFF during chart-color
// calibration so the green rectangles never contaminate sampled swatches.
// Set back to 1 for live strip aiming after color_ref.h is rebuilt.
#define ENABLE_ROI_OSD       0
#define N_FRAMES             8       // frames averaged per scan
#define INTER_FRAME_MS       50      // delay between frame captures
#define WARMUP_MS            1500

static VideoSetting g_config(VIDEO_VGA, CAM_FPS, VIDEO_JPEG, 1);
#if ENABLE_RTSP
static VideoSetting g_rtsp_config(VIDEO_VGA, CAM_FPS, VIDEO_H264, 0);
static RTSP         rtsp;
static StreamIO     videoToRtsp(1, 1);
#endif
static bool         g_rtsp_up = false;
static JPEGDEC g_jpeg;

// Request flags raised by Serial keys / web buttons, drained once in loop().
//   g_timed_request   : ENTER / 'd' / web 浸尿計時 -> start a timed read session
//   g_instant_request : 'g'   / web /api/scan      -> read all 10 pads at once
static bool g_timed_request   = false;
static bool g_instant_request = false;

// Timed-session state machine.
//   SESS_IDLE  : nothing running; loop() runs the live auto-snap.
//   SESS_TIMED : ENTER pressed (t=0); loop() commits each pad at its own
//                manufacturer reaction time, in time order.
enum SessionState : uint8_t { SESS_IDLE = 0, SESS_TIMED = 1 };
static SessionState g_session = SESS_IDLE;
static bool g_pad_committed[N_PADS];  // pad i already read+committed this session

// Idle live-snap: re-run roi_align this often so the OSD/web boxes track the
// strip in real time before the user presses ENTER.
#define ENABLE_IDLE_AUTO_ALIGN 0
#define ALIGN_INTERVAL_MS 1500
#if ENABLE_IDLE_AUTO_ALIGN
static uint32_t g_last_align_ms = 0;
#endif

// Per-frame pixel sums (reset every frame).
static uint32_t g_sum_r[N_PADS];
static uint32_t g_sum_g[N_PADS];
static uint32_t g_sum_b[N_PADS];
static uint32_t g_n[N_PADS];

// Per-scan storage of each frame's per-pad RGB mean. NaN marks an empty ROI.
static float g_frame_r[N_FRAMES][N_PADS];
static float g_frame_g[N_FRAMES][N_PADS];
static float g_frame_b[N_FRAMES][N_PADS];
static int   g_frame_count;

// Latest finalized scan; webui.cpp reads through a pointer to this.
static ScanResult g_result;

// Per-scan ROI offset estimated from the first frame's roi_align pass.
static int g_dx_offset = 0;
static int g_dy_offset = 0;
static bool g_roi_locked = false;  // false until first successful auto-align

// Stream JPEG over Serial instead of scanning. tools/capture_jpeg.py --preview.
static bool g_preview = false;
// WiFi available + webui started.
static bool g_webui_up = false;

static inline bool point_in_roi(int x, int y, const RoiRect &r) {
    return (x >= r.x0) && (x < r.x1) && (y >= r.y0) && (y < r.y1);
}

static inline int roi_index(int x, int y) {
    for (int i = 0; i < N_PADS; i++) {
        const RoiRect roi = g_roi_locked
            ? roi_offset(ROIS[i], g_dx_offset, g_dy_offset)
            : ROIS[i];
        if (point_in_roi(x, y, roi)) return i;
    }
    return -1;
}

// JPEGDEC callback. RGB8888 byte order on AmebaPro2: B,G,R,A. While
// accumulating into ROI sums we ALSO feed the pixel to roi_align — it costs
// one luma + chroma calculation per pixel and gives us auto-alignment "free".
static bool g_collect_align = false;  // gate roi_align observation per frame

static int on_jpeg_block(JPEGDRAW *pDraw) {
    const uint8_t *px = (const uint8_t *)pDraw->pPixels;
    const int w  = pDraw->iWidth;
    const int h  = pDraw->iHeight;
    const int x0 = pDraw->x;
    const int y0 = pDraw->y;

    for (int dy = 0; dy < h; dy++) {
        const int y = y0 + dy;
        if (y < 0 || y >= FRAME_H) continue;
        for (int dx = 0; dx < w; dx++) {
            const int x = x0 + dx;
            if (x < 0 || x >= FRAME_W) continue;
            const int pi = (dy * w + dx) * 4;
            const uint8_t b = px[pi + 0];
            const uint8_t g = px[pi + 1];
            const uint8_t r = px[pi + 2];

            if (g_collect_align) roi_align_observe(x, y, r, g, b);

            const int idx = roi_index(x, y);
            if (idx < 0) continue;
            g_sum_r[idx] += r;
            g_sum_g[idx] += g;
            g_sum_b[idx] += b;
            g_n[idx]     += 1;
        }
    }
    return 1;
}

static void reset_accumulators() {
    for (int i = 0; i < N_PADS; i++) {
        g_sum_r[i] = g_sum_g[i] = g_sum_b[i] = 0;
        g_n[i] = 0;
    }
}

static bool capture_one_frame(bool collect_align) {
    uint32_t img_addr = 0;
    uint32_t img_len  = 0;
    Camera.getImage(JPEG_CHANNEL, &img_addr, &img_len);
    if (img_addr == 0 || img_len == 0) {
        Serial.println(F("[err] no frame"));
        return false;
    }

    reset_accumulators();
    if (collect_align) roi_align_reset_frame();
    g_collect_align = collect_align;

    if (!g_jpeg.openRAM((uint8_t *)img_addr, (int)img_len, on_jpeg_block)) {
        Serial.println(F("[err] jpeg open failed"));
        g_collect_align = false;
        return false;
    }
    g_jpeg.setPixelType(RGB8888);
    const int ok = g_jpeg.decode(0, 0, 0);
    g_jpeg.close();
    g_collect_align = false;
    if (!ok) {
        Serial.println(F("[err] jpeg decode failed"));
        return false;
    }
    return true;
}

static void finalize_frame_means() {
    const int f = g_frame_count;
    if (f >= N_FRAMES) return;
    for (int i = 0; i < N_PADS; i++) {
        if (g_n[i] == 0) {
            g_frame_r[f][i] = NAN;
            g_frame_g[f][i] = NAN;
            g_frame_b[f][i] = NAN;
        } else {
            g_frame_r[f][i] = (float)g_sum_r[i] / (float)g_n[i];
            g_frame_g[f][i] = (float)g_sum_g[i] / (float)g_n[i];
            g_frame_b[f][i] = (float)g_sum_b[i] / (float)g_n[i];
        }
    }
    g_frame_count++;
}

static void print_pad_serial(int i, const PadReading &p) {
    Serial.print(F("["));
    Serial.print(PAD_NAMES[i]);
    Serial.print(F("] "));
    if (!p.valid) { Serial.println(F("no pixels")); return; }
    Serial.print(F("RGB=("));
    Serial.print(p.r); Serial.print(F(","));
    Serial.print(p.g); Serial.print(F(","));
    Serial.print(p.b);
    Serial.print(F(") Lab=("));
    Serial.print(p.lab.L, 1); Serial.print(F(","));
    Serial.print(p.lab.a, 1); Serial.print(F(","));
    Serial.print(p.lab.b, 1);
    Serial.print(F(") sigL="));
    Serial.print(p.sigma_L, 1);
    Serial.print(F(" used="));
    Serial.print(p.frames_used);
    Serial.print(F("/"));
    Serial.print(p.frames_used + p.frames_dropped);
    Serial.print(F(" -> "));
    Serial.print(p.match.level_label);
    Serial.print(F(" (dE="));
    Serial.print(p.match.delta_e, 1);
    Serial.print(F(", gap="));
    Serial.print(p.match.delta_e_runner_up - p.match.delta_e, 1);
    Serial.print(F(") "));
    if (!p.stable)    Serial.print(F("[shaky] "));
    if (!p.confident) Serial.print(F("[ambiguous] "));
    Serial.println(p.clinical_text);
    Serial.print(F("    病因： "));
    Serial.println(p.cause_text ? p.cause_text : "-");
}

static void draw_roi_overlay();  // defined below; used by the scan helpers

// Capture N_FRAMES into g_frame_*. If do_align, re-estimate and lock the offset
// from frame 0; otherwise keep the currently-locked offset frozen (used by a
// timed session, where alignment is fixed at ENTER). Returns usable frames.
static int capture_burst(bool do_align) {
    g_frame_count = 0;
    for (int k = 0; k < N_FRAMES; k++) {
        if (capture_one_frame(/*collect_align=*/ do_align && k == 0)) {
            finalize_frame_means();
            if (do_align && k == 0) {
                int dx = 0, dy = 0;
                if (roi_align_finalize(&dx, &dy)) {
                    g_dx_offset = dx;
                    g_dy_offset = dy;
                    g_roi_locked = true;
                }
            }
        }
        if (k < N_FRAMES - 1) delay(INTER_FRAME_MS);
    }
    webui_set_roi_offset(g_dx_offset, g_dy_offset, g_roi_locked);
    return g_frame_count;
}

// Run the trim-mean + match + interpret pipeline for one pad from the frames
// already in g_frame_*, store it into g_result, and echo it to Serial.
static void compute_pad(int i) {
    float pad_r[N_FRAMES], pad_g[N_FRAMES], pad_b[N_FRAMES];
    for (int f = 0; f < g_frame_count; f++) {
        pad_r[f] = g_frame_r[f][i];
        pad_g[f] = g_frame_g[f][i];
        pad_b[f] = g_frame_b[f][i];
    }
    PadReading pr = compute_pad_reading(pad_r, pad_g, pad_b, g_frame_count, i);
    interpret_pad(pr, i);
    g_result.pads[i] = pr;
    print_pad_serial(i, pr);
}

// Compact machine-readable line for tools/viewer.py to parse and overlay.
static void print_scan_result_line() {
    Serial.print(F("SCAN_RESULT"));
    for (int i = 0; i < N_PADS; i++) {
        const PadReading &p = g_result.pads[i];
        Serial.print('|');
        Serial.print(PAD_NAMES[i]);
        Serial.print('=');
        Serial.print(p.valid && p.match.level_label ? p.match.level_label : "?");
    }
    Serial.println();
}

// Calibration / debug path ('g' or /api/scan): read all 10 pads at once,
// ignoring reaction-time gating. Not a clinical reading.
static void instant_scan() {
    if (capture_burst(true) == 0) {
        Serial.println(F("[err] no usable frames in scan"));
        return;
    }
    g_result.timestamp_ms    = millis();
    g_result.frames_captured = g_frame_count;
    g_result.session_active  = false;
    for (int i = 0; i < N_PADS; i++) g_result.pad_committed[i] = false;

    Serial.println(F("=== instant scan (all pads, timing ignored) ==="));
    Serial.print(F("frames=")); Serial.println(g_frame_count);
    for (int i = 0; i < N_PADS; i++) compute_pad(i);
    print_scan_result_line();
    if (g_rtsp_up) draw_roi_overlay();
}

// Placeholder shown for a pad whose reaction time hasn't arrived yet.
static void mark_pad_pending(int i) {
    PadReading &p = g_result.pads[i];
    p.valid                   = false;
    p.r = p.g = p.b           = 200;
    p.sigma_L                 = 0;
    p.frames_used             = 0;
    p.frames_dropped          = 0;
    p.stable                  = false;
    p.confident               = false;
    p.match.level_idx         = -1;
    p.match.level_label       = "等待";
    p.match.delta_e           = 0;
    p.match.delta_e_runner_up = 0;
    p.severity                = SEV_UNKNOWN;
    p.clinical_text           = "尚未到讀取時間";
    p.cause_text              = "-";
}

// ENTER pressed: t=0 = now. Lock alignment on the freshly-seated strip and arm
// the per-pad timers. Pads are committed later by timed_session_service().
static void timed_session_start() {
    const uint32_t now = millis();
    reaction_window_start(now);

    g_session                = SESS_TIMED;
    g_result.timestamp_ms    = now;
    g_result.frames_captured = 0;
    g_result.session_active  = true;
    for (int i = 0; i < N_PADS; i++) {
        g_pad_committed[i]        = false;
        g_result.pad_committed[i] = false;
        mark_pad_pending(i);
    }

    Serial.println(F("=== timed session start (t=0 = ENTER) ==="));
    capture_burst(true);  // align once at ENTER, then freeze for the whole session
    if (g_rtsp_up) draw_roi_overlay();
    Serial.println(F("[rxn] each pad will be read at its reaction time"));
}

// Called every loop() while SESS_TIMED. Commits every pad whose reaction time
// has arrived (batching pads that share a time into one capture), then finishes
// the session once all 10 are committed.
static void timed_session_service() {
    const uint32_t now     = millis();
    const uint32_t elapsed = seconds_since_dip(now);

    bool due = false;
    for (int i = 0; i < N_PADS; i++) {
        if (!g_pad_committed[i] && elapsed >= PAD_REACTION_SEC[i]) { due = true; break; }
    }
    if (due) {
        if (capture_burst(false) > 0) {  // reuse the offset frozen at ENTER
            for (int i = 0; i < N_PADS; i++) {
                if (!g_pad_committed[i] && elapsed >= PAD_REACTION_SEC[i]) {
                    compute_pad(i);
                    g_pad_committed[i]        = true;
                    g_result.pad_committed[i] = true;
                    Serial.print(F("[rxn] committed "));
                    Serial.print(PAD_NAMES[i]);
                    Serial.print(F(" @ "));
                    Serial.print(elapsed);
                    Serial.println(F("s"));
                }
            }
            g_result.frames_captured = g_frame_count;
        }
        if (g_rtsp_up) draw_roi_overlay();
    }

    bool all_done = true;
    for (int i = 0; i < N_PADS; i++) {
        if (!g_pad_committed[i]) { all_done = false; break; }
    }
    if (all_done) {
        g_result.session_active = false;
        g_session               = SESS_IDLE;
        Serial.println(F("=== timed session complete ==="));
        print_scan_result_line();
    }
}

// One lightweight alignment pass (single frame, no averaging). Run on idle so
// the boxes snap onto the strip live before ENTER. Quiet to avoid log spam.
#if ENABLE_IDLE_AUTO_ALIGN
static void live_align_once() {
    roi_align_set_quiet(true);
    if (capture_one_frame(/*collect_align=*/ true)) {
        int dx = 0, dy = 0;
        if (roi_align_finalize(&dx, &dy)) {
            g_dx_offset  = dx;
            g_dy_offset  = dy;
            g_roi_locked = true;
            webui_set_roi_offset(g_dx_offset, g_dy_offset, g_roi_locked);
            if (g_rtsp_up) draw_roi_overlay();
        }
    }
    roi_align_set_quiet(false);
}
#endif

static void print_roi_layout() {
    for (int i = 0; i < N_PADS; i++) {
        const RoiRect r = g_roi_locked
            ? roi_offset(ROIS[i], g_dx_offset, g_dy_offset)
            : ROIS[i];
        const bool ok = (r.x0 >= 0 && r.y0 >= 0 && r.x1 <= FRAME_W &&
                         r.y1 <= FRAME_H && r.x0 < r.x1 && r.y0 < r.y1);
        Serial.print(F("ROI["));
        Serial.print(PAD_NAMES[i]);
        Serial.print(F("] x="));
        Serial.print(r.x0); Serial.print(F(".."));
        Serial.print(r.x1); Serial.print(F(" y="));
        Serial.print(r.y0); Serial.print(F(".."));
        Serial.print(r.y1);
        if (g_roi_locked) {
            Serial.print(F(" (off dx="));
            Serial.print(g_dx_offset); Serial.print(F(" dy="));
            Serial.print(g_dy_offset); Serial.print(F(")"));
        }
        Serial.println(ok ? F(" OK") : F(" OUT_OF_FRAME"));
    }
}

// Base64 JPEG dump for tools/decode_serial_jpeg.py.
static const char B64_CHARS[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

static void serial_dump_jpeg() {
    uint32_t img_addr = 0;
    uint32_t img_len  = 0;
    Camera.getImage(JPEG_CHANNEL, &img_addr, &img_len);
    if (img_addr == 0 || img_len == 0) {
        Serial.println(F("[err] no frame to dump"));
        return;
    }
    Serial.print(F("---JPEG_BEGIN bytes="));
    Serial.print(img_len);
    Serial.println(F("---"));

    const uint8_t *src = (const uint8_t *)img_addr;
    char line[80];
    int  line_pos = 0;
    uint32_t i = 0;
    while (i + 3 <= img_len) {
        const uint32_t v = ((uint32_t)src[i] << 16)
                         | ((uint32_t)src[i + 1] << 8)
                         |  (uint32_t)src[i + 2];
        line[line_pos++] = B64_CHARS[(v >> 18) & 0x3F];
        line[line_pos++] = B64_CHARS[(v >> 12) & 0x3F];
        line[line_pos++] = B64_CHARS[(v >> 6)  & 0x3F];
        line[line_pos++] = B64_CHARS[ v        & 0x3F];
        i += 3;
        if (line_pos >= 76) {
            line[line_pos] = 0;
            Serial.println(line);
            line_pos = 0;
        }
    }
    if (i < img_len) {
        const uint32_t rem = img_len - i;
        uint32_t v = (uint32_t)src[i] << 16;
        if (rem == 2) v |= (uint32_t)src[i + 1] << 8;
        line[line_pos++] = B64_CHARS[(v >> 18) & 0x3F];
        line[line_pos++] = B64_CHARS[(v >> 12) & 0x3F];
        line[line_pos++] = (rem == 2) ? B64_CHARS[(v >> 6) & 0x3F] : '=';
        line[line_pos++] = '=';
    }
    if (line_pos > 0) {
        line[line_pos] = 0;
        Serial.println(line);
    }
    Serial.println(F("---JPEG_END---"));
}

// Draw the 10 ROI boxes onto the H264 RTSP channel as an OSD overlay. Both the
// RTSP channel and the analysis JPEG channel are VGA, so ROIS[] coordinates map
// 1:1; after a scan we redraw using the locked auto-align offset so the boxes
// track where the firmware actually sampled.
static void draw_roi_overlay() {
#if !ENABLE_ROI_OSD
    return;  // clean H264/RTSP frames for color calibration
#endif
    OSD.createBitmap(RTSP_CHANNEL);
    for (int i = 0; i < N_PADS; i++) {
        const RoiRect r = g_roi_locked
            ? roi_offset(ROIS[i], g_dx_offset, g_dy_offset)
            : ROIS[i];
        OSD.drawRect(RTSP_CHANNEL, r.x0, r.y0, r.x1, r.y1, 2, OSD_COLOR_GREEN);
    }
    OSD.update(RTSP_CHANNEL);
}

// Bring up the H264 -> RTSP pipeline and the OSD overlay. Call only after WiFi
// is connected (RTSP needs an IP). Returns true on success.
#if ENABLE_RTSP
static bool rtsp_begin() {
    rtsp.configVideo(g_rtsp_config);
    rtsp.begin();
    videoToRtsp.registerInput(Camera.getStream(RTSP_CHANNEL));
    videoToRtsp.registerOutput(rtsp);
    if (videoToRtsp.begin() != 0) {
        Serial.println(F("[rtsp] StreamIO link failed"));
        return false;
    }
    Camera.channelBegin(RTSP_CHANNEL);

    OSD.configVideo(RTSP_CHANNEL, g_rtsp_config);
    OSD.begin();
    draw_roi_overlay();

    Serial.print(F("[rtsp] streaming rtsp://"));
    Serial.print(WiFi.localIP());
    Serial.print(F(":"));
    Serial.print(rtsp.getPort());
    Serial.println();
    return true;
}
#endif

// Serial commands:
//   ENTER / d = start a timed session (t=0=now; each pad read at its reaction
//               time, in time order)
//   g = instant scan (all 10 pads now — calibration/debug, timing ignored)
//   c = dump JPEG (base64)   r = print current ROIs
//   v = preview on           s = preview off
//   x = cancel session / reset reaction window
static void handle_serial_command() {
    while (Serial.available() > 0) {
        const int c = Serial.read();
        if      (c == '\n' || c == '\r') g_timed_request = true;
        else if (c == 'd' || c == 'D')   g_timed_request = true;
        else if (c == 'g' || c == 'G')   g_instant_request = true;
        else if (c == 'c' || c == 'C') serial_dump_jpeg();
        else if (c == 'r' || c == 'R') print_roi_layout();
        else if (c == 'v' || c == 'V') { g_preview = true;  Serial.println(F("[preview] on")); }
        else if (c == 's' || c == 'S') { g_preview = false; Serial.println(F("[preview] off")); }
        else if (c == 'x' || c == 'X') {
            reaction_window_reset();
            g_session = SESS_IDLE;
            g_result.session_active = false;
            Serial.println(F("[rxn] reset"));
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.println(F("[amb82-urine-reader] boot"));

    // Configure both channels before videoInit: ch0 H264 (RTSP+OSD), ch2 JPEG
    // (analysis). The JPEG channel starts now so warmup + scanning work; the
    // RTSP channel starts in rtsp_begin() once WiFi is up.
#if ENABLE_RTSP
    Camera.configVideoChannel(RTSP_CHANNEL, g_rtsp_config);
#endif
    Camera.configVideoChannel(JPEG_CHANNEL, g_config);
    Camera.videoInit();
    Camera.channelBegin(JPEG_CHANNEL);

    print_roi_layout();
    delay(WARMUP_MS);  // let auto-exposure settle

    // WiFi + web UI. Skip if WIFI_SSID is empty (Serial-only mode).
    // WIFI_AP_MODE=1 => board hosts the hotspot; phone/PC joins it directly.
    if (WIFI_SSID[0] != '\0') {
        if (webui_begin(WIFI_SSID, WIFI_PASSWORD, WIFI_AP_MODE)) {
            webui_set_result(&g_result);
            webui_print_url();
            g_webui_up = true;
#if ENABLE_RTSP
            g_rtsp_up = rtsp_begin();
#endif
        } else {
            Serial.println(F("[webui] disabled (WiFi failed)"));
        }
    } else {
        Serial.println(F("[webui] disabled (no SSID in wifi_credentials.h)"));
    }

    Serial.println(F("[amb82-urine-reader] ready (idle; align strip, then press ENTER)"));
    Serial.println(F("[cmd] ENTER/d=timed read  g=instant scan  c=dump JPEG  r=ROIs  v/s=preview  x=reset"));
}

void loop() {
    handle_serial_command();

    if (g_webui_up) {
        int action = 0;
        webui_loop(&action);
        if (action == 1) {
            g_timed_request = true;   // web 浸尿計時 -> timed session
        } else if (action == 2) {
            reaction_window_reset();
            g_session = SESS_IDLE;
            g_result.session_active = false;
            Serial.println(F("[rxn] reset via webui"));
        } else if (action == 3) {
            g_instant_request = true; // web /api/scan -> instant scan
        }
    }

    // RTSP streams on its own task. The main loop is a small state machine:
    //   preview  -> dump JPEG for calibration tooling
    //   ENTER    -> start a timed read session (t=0=now)
    //   SESS_TIMED -> commit each pad at its reaction time
    //   'g'      -> instant all-pad scan
    //   idle     -> live auto-snap so the boxes track the strip before ENTER
    if (g_preview) {
        serial_dump_jpeg();
    } else if (g_timed_request) {
        g_timed_request = false;
        timed_session_start();
    } else if (g_session == SESS_TIMED) {
        timed_session_service();
        delay(5);
    } else if (g_instant_request) {
        g_instant_request = false;
        instant_scan();
    } else {
#if ENABLE_IDLE_AUTO_ALIGN
        if (millis() - g_last_align_ms > ALIGN_INTERVAL_MS) {
            g_last_align_ms = millis();
            live_align_once();
        }
#endif
        delay(10);
    }
}
