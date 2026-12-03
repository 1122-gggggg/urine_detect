// Arduino.h must precede VideoStream.h: the latter uses Arduino's String type
// and the rt_printf macros, both defined via Arduino.h. Including it first
// breaks with "'String' does not name a type" / calloc-not-declared errors.
#include <Arduino.h>
#include <WiFi.h>
#include "VideoStream.h"
#include "webui.h"
#include "interpret.h"
#include "roi_config.h"

// Camera channel served by /frame.jpg. Must match JPEG_CHANNEL in the .ino.
// getImage only fires the snapshot callback on the snapshot channel (ch0); ch2
// is a stream-only channel, so getImage(2) blocks forever and wedges loop().
#define WEBUI_CAM_CHANNEL 0

// Realtek AmebaPro2 ships the standard Arduino WiFi API (WiFi.h, WiFiServer,
// WiFiClient). No HTTPS — this is a LAN device for home use, the disclaimer
// covers patient-data sensitivity at the UX layer.

// BSP WiFi.disablePowerSave() is mislabeled: it calls wifi_set_powersave_mode(1,1),
// and IPS_MODE_NORMAL/LPS_MODE_NORMAL == 1 == ENABLE. To actually disable power save
// (so app-initiated TCP TX doesn't stall while the radio sleeps between beacons) we
// call the C driver API directly with (IPS_MODE_NONE=0, LPS_MODE_NONE=0).
extern "C" int wifi_set_powersave_mode(unsigned char ips_mode, unsigned char lps_mode);

static void webui_disable_powersave() {
    wifi_set_powersave_mode(0, 0);
    Serial.println(F("[webui] WiFi power-save OFF"));
}

static WiFiServer        g_server(80);
static const ScanResult *g_latest = nullptr;

// Latest auto-align offset pushed from the .ino, so /api/rois draws the boxes
// where the firmware actually samples (base ROI + roi_align translation).
static int  g_roi_dx = 0;
static int  g_roi_dy = 0;
static bool g_roi_locked = false;

// Inline HTML+CSS+JS. Kept as a single PROGMEM-style const so we don't burn
// heap building the page per request. Polls /api/result every 2s — fast enough
// for the reaction-time countdown but light on the MCU.
static const char INDEX_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="zh-Hant"><head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>尿液試紙判讀</title>
<style>
 *{box-sizing:border-box;font-family:-apple-system,"Noto Sans TC",sans-serif}
 body{margin:0;padding:12px;background:#f6f7f9;color:#222}
 h1{font-size:1.2em;margin:0 0 8px}
 .bar{display:flex;gap:8px;align-items:center;margin-bottom:8px}
 .bar button{flex:1;padding:10px;border:0;border-radius:8px;font-size:1em;color:#fff}
 .bar .dip{background:#1976d2}
 .bar .reset{background:#777}
 .bar .cam{background:#388e3c}
 #camwrap{position:relative;margin-bottom:8px;display:none}
 #cam{width:100%;display:block;border-radius:8px;background:#000}
 #camov{position:absolute;left:0;top:0;width:100%;height:100%;pointer-events:none}
 .state{font-size:.9em;padding:8px;border-radius:6px;background:#e8eef7;margin-bottom:8px}
 .grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
 .pad{border-radius:8px;padding:8px;background:#fff;box-shadow:0 1px 2px rgba(0,0,0,.08)}
 .pad .name{font-weight:700;display:flex;justify-content:space-between;align-items:center}
 .pad .swatch{width:14px;height:14px;border-radius:50%;border:1px solid #999}
 .pad .lvl{font-size:1.4em;margin:2px 0}
 .pad .txt{font-size:.85em;color:#444;line-height:1.3}
 .pad .cause{font-size:.78em;color:#555;line-height:1.3;margin-top:4px;padding:4px 6px;background:#fafafa;border-left:3px solid #bbb;border-radius:3px}
 .pad .cause b{color:#444;margin-right:4px}
 .pad .meta{font-size:.7em;color:#888;margin-top:4px}
 .sev-1{border-left:6px solid #4caf50} /* normal */
 .sev-2{border-left:6px solid #ff9800} /* caution */
 .sev-3{border-left:6px solid #f44336} /* abnormal */
 .sev-0{border-left:6px solid #ccc}    /* unknown */
 .stale{opacity:.45}
 .disc{font-size:.75em;color:#666;margin-top:12px;padding:8px;border:1px dashed #bbb;border-radius:6px}
</style></head><body>
<h1>尿液試紙判讀</h1>
<div class="bar">
 <button class="dip" onclick="post('/api/dip')">對準後開始計時讀取</button>
 <button class="reset" onclick="post('/api/reset')">重設</button>
 <button class="cam" onclick="toggleCam()">📷 校正</button>
</div>
<div id="camwrap">
 <img id="cam" alt="camera">
 <svg id="camov" viewBox="0 0 640 480" preserveAspectRatio="none"></svg>
</div>
<div id="state" class="state">等待中…</div>
<div id="grid" class="grid"></div>
<div id="disc" class="disc"></div>
<script>
const sevClass=s=>'pad sev-'+s;
async function refresh(){
 try{
  const r=await fetch('/api/result',{cache:'no-store'});
  if(!r.ok)return;
  const d=await r.json();
  document.getElementById('state').textContent=d.state_text;
  document.getElementById('disc').textContent=d.disclaimer;
  const g=document.getElementById('grid');g.innerHTML='';
  for(const p of d.pads){
   const stale=p.window==='pending'||p.window==='expired';
   const swatch=`rgb(${p.r},${p.g},${p.b})`;
   const node=document.createElement('div');
   node.className=sevClass(p.severity)+(stale?' stale':'');
   node.innerHTML=`<div class="name"><span>${p.name}</span>
     <span class="swatch" style="background:${swatch}"></span></div>
    <div class="lvl">${p.level}</div>
    <div class="txt">${p.text}</div>
    <div class="cause"><b>可能病因:</b>${p.cause}</div>
    <div class="meta">${p.window_text} · ΔE=${p.delta_e.toFixed(1)} · σL=${p.sigma_l.toFixed(1)}</div>`;
   g.appendChild(node);
  }
  if(camOn)loadRois();
 }catch(e){}
}
async function post(u){await fetch(u,{method:'POST'});refresh();}
let camOn=false,roisDrawn=false;
const cam=document.getElementById('cam');
async function loadRois(){
 try{const r=await fetch('/api/rois',{cache:'no-store'});if(!r.ok)return;
  const d=await r.json();const sv=document.getElementById('camov');
  sv.setAttribute('viewBox','0 0 '+d.fw+' '+d.fh);
  let s='';for(const b of d.rois){
   s+='<rect x="'+b.x0+'" y="'+b.y0+'" width="'+(b.x1-b.x0)+'" height="'+(b.y1-b.y0)+
      '" fill="none" stroke="#ff2d2d" stroke-width="1" vector-effect="non-scaling-stroke"/>';
   s+='<text x="'+b.x0+'" y="'+(b.y0-2)+'" fill="#ff2d2d" font-size="13">'+b.name+'</text>';}
  sv.innerHTML=s;roisDrawn=true;
 }catch(e){}
}
function tickCam(){if(camOn)cam.src='/frame.jpg?t='+Date.now();}
cam.onload=()=>{if(camOn)setTimeout(tickCam,250);};
cam.onerror=()=>{if(camOn)setTimeout(tickCam,800);};
function toggleCam(){
 camOn=!camOn;
 document.getElementById('camwrap').style.display=camOn?'block':'none';
 if(camOn){if(!roisDrawn)loadRois();tickCam();}
}
setInterval(refresh,2000);refresh();
</script></body></html>)HTML";

static const char *severity_int(Severity s) {
    switch (s) {
        case SEV_NORMAL:   return "1";
        case SEV_CAUTION:  return "2";
        case SEV_ABNORMAL: return "3";
        default:           return "0";
    }
}

static const char *window_state_key(PadWindowState s) {
    switch (s) {
        case PWS_PENDING:   return "pending";
        case PWS_IN_WINDOW: return "in_window";
        case PWS_EXPIRED:   return "expired";
        default:            return "idle";
    }
}

static const char *window_state_text_zh(PadWindowState s, uint32_t until) {
    static char buf[40];
    switch (s) {
        case PWS_PENDING:
            snprintf(buf, sizeof(buf), "尚需 %lus", (unsigned long)until);
            return buf;
        case PWS_IN_WINDOW:
            snprintf(buf, sizeof(buf), "讀取中 (剩 %lus)", (unsigned long)until);
            return buf;
        case PWS_EXPIRED: return "已超出讀取時間";
        default:          return "未開始計時";
    }
}

static const char *rxn_state_text(ReactionState rs, uint32_t since) {
    static char buf[48];
    switch (rs) {
        case RXN_IDLE:    return "尚未開始：對準試紙後按「對準後開始計時讀取」";
        case RXN_READING:
            snprintf(buf, sizeof(buf), "計時讀取中：已 %lus", (unsigned long)since);
            return buf;
        case RXN_DONE:    return "全部試紙格已讀取完成，可重設";
    }
    return "";
}

// Minimal HTTP — read until \r\n\r\n or 1KB. We only need the request line.
static bool read_request(WiFiClient &c, char *method, int mlen,
                                       char *path,   int plen) {
    char line[256];
    int  n = 0;
    uint32_t t0 = millis();
    while (c.connected() && (millis() - t0) < 1500) {
        if (!c.available()) { delay(1); continue; }
        char ch = c.read();
        if (n < (int)sizeof(line) - 1) line[n++] = ch;
        if (ch == '\n') break;
    }
    line[n] = 0;
    // Drain remaining headers (don't care about body for our 3 routes).
    while (c.available()) c.read();

    if (n == 0) return false;
    int i = 0;
    while (i < n && line[i] != ' ' && i < mlen - 1) { method[i] = line[i]; i++; }
    method[i] = 0;
    if (line[i] != ' ') return false;
    i++;
    int j = 0;
    while (i < n && line[i] != ' ' && j < plen - 1) { path[j++] = line[i++]; }
    path[j] = 0;
    return true;
}

// AmebaPro2's WiFiClient::write maps to a single lwip_send with no internal
// chunking (server_drv send_data #if 1 path) and does NOT resend the unsent
// tail, so one big write of a >~4KB page or a multi-KB JPEG silently truncates
// or fails entirely (blank page / black camera). Send in bounded chunks and
// honor the returned byte count, retrying the remainder until done or stalled.
static void write_all(WiFiClient &c, const uint8_t *data, size_t len) {
    size_t off = 0;
    uint32_t t0 = millis();
    while (off < len && c.connected() && (millis() - t0) < 6000) {
        size_t chunk = len - off;
        if (chunk > 1024) chunk = 1024;
        size_t n = c.write(data + off, chunk);
        if (n == 0) { delay(2); continue; }
        off += n;
        t0 = millis();
    }
}

static void send_html(WiFiClient &c) {
    c.print(F("HTTP/1.1 200 OK\r\n"
              "Content-Type: text/html; charset=utf-8\r\n"
              "Cache-Control: no-store\r\n"
              "Connection: close\r\n\r\n"));
    write_all(c, (const uint8_t *)INDEX_HTML, strlen(INDEX_HTML));
}

static void send_204(WiFiClient &c) {
    c.print(F("HTTP/1.1 204 No Content\r\nConnection: close\r\n\r\n"));
}

static void send_404(WiFiClient &c) {
    c.print(F("HTTP/1.1 404 Not Found\r\nConnection: close\r\n\r\n"));
}

// Serve the latest camera JPEG straight from the channel buffer (no re-encode,
// no heap copy). The browser <img> polls this with a cache-bust query.
static void send_frame_jpeg(WiFiClient &c) {
    uint32_t addr = 0, len = 0;
    Camera.getImage(WEBUI_CAM_CHANNEL, &addr, &len);
    if (addr == 0 || len == 0) {
        c.print(F("HTTP/1.1 503 Service Unavailable\r\nConnection: close\r\n\r\n"));
        return;
    }
    c.print(F("HTTP/1.1 200 OK\r\n"
              "Content-Type: image/jpeg\r\n"
              "Cache-Control: no-store\r\n"
              "Connection: close\r\n"
              "Content-Length: "));
    c.print(len);
    c.print(F("\r\n\r\n"));
    write_all(c, (const uint8_t *)addr, (size_t)len);
}

// ROI rectangles in 640x480 frame space, base geometry + live auto-align
// offset, so the overlay matches exactly where the firmware samples.
static void send_rois(WiFiClient &c) {
    c.print(F("HTTP/1.1 200 OK\r\n"
              "Content-Type: application/json; charset=utf-8\r\n"
              "Cache-Control: no-store\r\nConnection: close\r\n\r\n"));
    const int ddx = g_roi_locked ? g_roi_dx : 0;
    const int ddy = g_roi_locked ? g_roi_dy : 0;
    c.print(F("{\"fw\":")); c.print(FRAME_W);
    c.print(F(",\"fh\":")); c.print(FRAME_H);
    c.print(F(",\"locked\":")); c.print(g_roi_locked ? F("true") : F("false"));
    c.print(F(",\"dx\":")); c.print(g_roi_dx);
    c.print(F(",\"dy\":")); c.print(g_roi_dy);
    c.print(F(",\"rois\":["));
    for (int i = 0; i < N_PADS; i++) {
        if (i) c.write(',');
        c.print(F("{\"name\":\""));
        c.print(PAD_NAMES[i]);  // PAD_NAMES are ASCII; no JSON escaping needed
        c.print(F("\",\"x0\":")); c.print(ROIS[i].x0 + ddx);
        c.print(F(",\"y0\":"));   c.print(ROIS[i].y0 + ddy);
        c.print(F(",\"x1\":"));   c.print(ROIS[i].x1 + ddx);
        c.print(F(",\"y1\":"));   c.print(ROIS[i].y1 + ddy);
        c.print(F("}"));
    }
    c.print(F("]}"));
}

// Escape ASCII control chars + quote + backslash. UTF-8 bytes pass through
// (browsers decode them; our clinical text is the only source of multibyte).
static void json_escape_to(WiFiClient &c, const char *s) {
    if (!s) return;
    while (*s) {
        unsigned char u = (unsigned char)*s++;
        if (u == '"' || u == '\\') { c.write('\\'); c.write((char)u); }
        else if (u == '\n')        { c.print(F("\\n")); }
        else if (u == '\r')        { c.print(F("\\r")); }
        else if (u < 0x20)         { /* skip other control bytes */ }
        else                       { c.write((char)u); }
    }
}

static void send_json(WiFiClient &c) {
    c.print(F("HTTP/1.1 200 OK\r\n"
              "Content-Type: application/json; charset=utf-8\r\n"
              "Cache-Control: no-store\r\n"
              "Connection: close\r\n\r\n"));

    const uint32_t now = millis();
    const ReactionState rs = reaction_state(now);
    const uint32_t since   = seconds_since_dip(now);

    c.print(F("{\"state\":\""));
    switch (rs) {
        case RXN_IDLE:    c.print(F("idle"));    break;
        case RXN_READING: c.print(F("reading")); break;
        case RXN_DONE:    c.print(F("done"));    break;
    }
    c.print(F("\",\"state_text\":\""));
    json_escape_to(c, rxn_state_text(rs, since));
    c.print(F("\",\"disclaimer\":\""));
    json_escape_to(c, clinical_disclaimer_zh());
    c.print(F("\",\"pads\":["));

    if (!g_latest) {
        // No reading yet — emit empty placeholder pads so UI lays out the grid.
        for (int i = 0; i < N_PADS; i++) {
            if (i) c.write(',');
            c.print(F("{\"name\":\""));
            json_escape_to(c, PAD_NAMES[i]);
            c.print(F("\",\"level\":\"--\",\"text\":\"等待第一次讀取\","
                     "\"cause\":\"-\","
                     "\"severity\":\"0\",\"r\":200,\"g\":200,\"b\":200,"
                     "\"delta_e\":0,\"sigma_l\":0,\"window\":\""));
            c.print(window_state_key(pad_window_state(i, now)));
            c.print(F("\",\"window_text\":\""));
            json_escape_to(c, window_state_text_zh(
                pad_window_state(i, now),
                seconds_until_pad_window_close(i, now)));
            c.print(F("\"}"));
        }
    } else {
        const bool active = g_latest->session_active;
        for (int i = 0; i < N_PADS; i++) {
            const PadReading &p      = g_latest->pads[i];
            const bool       committed = g_latest->pad_committed[i];

            // During a timed session the window field reflects read progress
            // (committed / counting down). Outside a session it falls back to
            // the reaction-window state machine (instant scan, legacy dip).
            const char *wkey;
            char        wbuf[40];
            const char *wtext;
            if (committed) {
                wkey = "committed";
                snprintf(wbuf, sizeof(wbuf), "已讀取 (%us)",
                         (unsigned)PAD_REACTION_SEC[i]);
                wtext = wbuf;
            } else if (active) {
                wkey = "pending";
                snprintf(wbuf, sizeof(wbuf), "讀取倒數 %lus",
                         (unsigned long)seconds_until_pad_read(i, now));
                wtext = wbuf;
            } else {
                const PadWindowState ws = pad_window_state(i, now);
                const uint32_t until = (ws == PWS_PENDING)
                    ? seconds_until_pad_window_open(i, now)
                    : seconds_until_pad_window_close(i, now);
                wkey  = window_state_key(ws);
                wtext = window_state_text_zh(ws, until);
            }

            if (i) c.write(',');
            c.print(F("{\"name\":\""));
            json_escape_to(c, PAD_NAMES[i]);
            c.print(F("\",\"level\":\""));
            json_escape_to(c, p.match.level_label ? p.match.level_label : "?");
            c.print(F("\",\"text\":\""));
            json_escape_to(c, p.clinical_text ? p.clinical_text : "");
            c.print(F("\",\"cause\":\""));
            json_escape_to(c, p.cause_text ? p.cause_text : "-");
            c.print(F("\",\"severity\":\""));
            c.print(severity_int(p.severity));
            c.print(F("\",\"r\":")); c.print(p.r);
            c.print(F(",\"g\":"));   c.print(p.g);
            c.print(F(",\"b\":"));   c.print(p.b);
            c.print(F(",\"delta_e\":")); c.print(p.match.delta_e, 1);
            c.print(F(",\"sigma_l\":")); c.print(p.sigma_L, 1);
            c.print(F(",\"window\":\""));
            c.print(wkey);
            c.print(F("\",\"window_text\":\""));
            json_escape_to(c, wtext);
            c.print(F("\"}"));
        }
    }
    c.print(F("]}"));
}

bool webui_begin(const char *ssid, const char *password, bool ap_mode) {
    if (ap_mode) {
        Serial.print(F("[webui] starting AP: "));
        Serial.println(ssid);
        char channel[] = "1";  // 2.4G ch 1; clients just pick the SSID
        int status = WiFi.apbegin((char *)ssid, (char *)password, channel, 0);
        if (status != WL_CONNECTED) {
            Serial.println(F("[webui] AP start FAILED (password >= 8 chars?)"));
            return false;
        }
        webui_disable_powersave();
        g_server.begin();
        return true;
    }

    Serial.print(F("[webui] connecting to "));
    Serial.println(ssid);

    // Single WiFi.begin() over a phone hotspot is flaky (intermittent
    // reason 65533). The proven reference sketch retries; mirror that.
    int status = WL_IDLE_STATUS;
    for (int attempt = 0; attempt < 8 && status != WL_CONNECTED; attempt++) {
        if (attempt) {
            Serial.print(F("[webui] retry "));
            Serial.println(attempt);
        }
        WiFi.begin((char *)ssid, (char *)password);
        uint32_t t0 = millis();
        while ((status = WiFi.status()) != WL_CONNECTED && (millis() - t0) < 6000) {
            delay(250);
            Serial.print('.');
        }
        Serial.println();
    }

    if (status != WL_CONNECTED) {
        Serial.println(F("[webui] WiFi connect FAILED"));
        return false;
    }
    Serial.print(F("[webui] connected, ip="));
    Serial.println(WiFi.localIP());
    webui_disable_powersave();
    g_server.begin();
    return true;
}

void webui_print_url() {
    IPAddress ip = WiFi.localIP();
    Serial.print(F("[webui] http://"));
    Serial.print(ip);
    Serial.println(F("/"));
}

void webui_set_result(const ScanResult *result) {
    g_latest = result;
}

void webui_set_roi_offset(int dx, int dy, bool locked) {
    g_roi_dx = dx;
    g_roi_dy = dy;
    g_roi_locked = locked;
}

void webui_loop(int *dip_or_reset_out) {
    if (dip_or_reset_out) *dip_or_reset_out = 0;
    WiFiClient c = g_server.available();
    if (!c) return;

    char method[8]  = {0};
    char path[64]   = {0};
    if (!read_request(c, method, sizeof(method), path, sizeof(path))) {
        c.stop();
        return;
    }

    // Drop any query string so exact-match routing works (/frame.jpg?t=123).
    char *q = strchr(path, '?');
    if (q) *q = 0;

    if (strcmp(path, "/") == 0 || strcmp(path, "/index.html") == 0) {
        send_html(c);
    } else if (strcmp(path, "/api/result") == 0) {
        send_json(c);
    } else if (strcmp(path, "/frame.jpg") == 0) {
        send_frame_jpeg(c);
    } else if (strcmp(path, "/api/rois") == 0) {
        send_rois(c);
    } else if (strcmp(path, "/api/scan") == 0) {
        send_204(c);
        if (dip_or_reset_out) *dip_or_reset_out = 3;
    } else if (strcmp(path, "/api/dip") == 0) {
        send_204(c);
        if (dip_or_reset_out) *dip_or_reset_out = 1;
    } else if (strcmp(path, "/api/reset") == 0) {
        send_204(c);
        if (dip_or_reset_out) *dip_or_reset_out = 2;
    } else {
        send_404(c);
    }
    c.stop();
}
