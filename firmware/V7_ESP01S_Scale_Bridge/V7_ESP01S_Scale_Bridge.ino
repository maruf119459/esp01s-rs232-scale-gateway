/**************************************************************
 *  ESP-01S RS232 Weight-Scale IoT Gateway  (firmware V7-8266)
 *  -----------------------------------------------------------
 *  Target board : ESP-01S (ESP8266EX, 1 MB flash)
 *                 Arduino IDE board: "Generic ESP8266 Module",
 *                 Flash size "1MB (FS:none)", CPU 80 or 160 MHz
 *  Arduino core : ESP8266 Arduino core 3.1.x
 *  Libraries    : WiFiManager (tzapu) 2.0.x
 *
 *  What this firmware does (matches the paper, Section III):
 *  - Reads ASCII lines from a legacy RS232 scale on UART0
 *    (GPIO3 RX / GPIO1 TX) through a MAX3232-class converter
 *  - 64-byte CR/LF line framer with discard-until-terminator
 *  - Protocol-tolerant parser + validator (finite, |w| <= 1e6)
 *  - Freshness tracker: reading is STALE after 5 s of silence
 *  - Three simultaneous consumer interfaces
 *      1) Telnet text stream, up to 3 clients
 *         - "parsed" mode : formatted lines, change-driven,
 *                           optional keep-alive resend, [STALE]
 *         - "raw" mode    : byte-exact copy of the scale stream
 *      2) HTTP  GET /weight  -> JSON (CORS enabled)
 *      3) HTTP  GET /        -> self-hosted dashboard
 *  - Writability-gated broadcast: a line is written to a Telnet
 *    client only if the TCP send buffer can take all of it
 *    (availableForWrite), so the write never waits and a stalled
 *    client can never block the UART intake path
 *  - mDNS name  <hostname>.local
 *  - WPA2-protected WiFiManager portal, 9 application parameters,
 *    300 s inactivity timeout, three entry points:
 *      button press within 2 s after power-up,
 *      1.5 s runtime long-press,
 *      failover after 8 failed 5 s Wi-Fi checks (~40 s)
 *  - Validated EEPROM configuration (magic word + version,
 *    strings re-terminated and sanitised, numbers clamped)
 *
 *  ESP-01S pin use
 *    GPIO3 (RX)  <- MAX3232 R1OUT   (scale data in)
 *    GPIO1 (TX)  -> MAX3232 T1IN    (scale commands out, optional;
 *                                    ROM boot messages also appear here)
 *    GPIO0       -> push-button to GND (config). NOTE: GPIO0 must NOT be
 *                   held low at reset (that selects flash mode), so the
 *                   boot entry is "press within 2 s after power-up".
 *    GPIO2       -> debug log (Serial1, TX only, 115200) / blue LED
 *
 *  Experiment switch:
 *    WRITABILITY_GATE = 1 -> gated, non-blocking broadcast (normal)
 *    WRITABILITY_GATE = 0 -> plain blocking WiFiClient::write()
 *                            (only for the stalled-client experiment)
 **************************************************************/

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <ESP8266mDNS.h>
#include <WiFiManager.h>
#include <EEPROM.h>
#include <math.h>
#include <string.h>
#include <ctype.h>

/**************************************************************
 *                  BUILD-TIME OPTIONS
 **************************************************************/
#define WRITABILITY_GATE      1          // 1 = gated (default), 0 = ungated (experiment only)
#define PORTAL_PASSWORD       "scalebridge"   // WPA2 passphrase of the setup AP (>= 8 chars) - change per site
#define FW_VERSION            "V7-8266"
#define DEBUG_LOG             1          // 1 = log to Serial1 (GPIO2, TX only)

/**************************************************************
 *                  HARDWARE CONFIGURATION
 **************************************************************/
// ESP-01S: scale on UART0 (GPIO3 RX, GPIO1 TX); debug on UART1 TX (GPIO2)
#define CONFIG_BUTTON_PIN     0          // GPIO0 push-button to GND
#define UART_RX_BUFFER        256        // UART driver RX ring buffer (bytes) - used in the paper's model
const unsigned long BOOT_WINDOW_MS = 2000; // press button within this window after power-up -> portal

/**************************************************************
 *                  TIMING CONSTANTS
 **************************************************************/
const unsigned long BUTTON_LONGPRESS_MS  = 1500;
const unsigned long STALE_MS             = 5000;
const unsigned long WIFI_CHECK_MS        = 5000;
const int           WIFI_FAIL_THRESHOLD  = 8;      // 8 x 5 s ~= 40 s
const unsigned long PORTAL_TIMEOUT_S     = 300;
const float         CHANGE_EPS           = 0.0005f; // change of one 0.001 display step or more
const float         MAX_ABS_WEIGHT       = 1.0e6f;

#define MAX_CLIENTS           3
#define LINE_BUF              64

// Forward declaration: the Arduino IDE puts automatic function prototypes
// above the definition of this type, and the sketch does not compile without it.
struct LineFramer;

/**************************************************************
 *                  EEPROM CONFIGURATION
 **************************************************************/
#define EEPROM_SIZE           512
#define CFG_MAGIC             0xA5C3
#define CFG_VERSION           7

enum FrameFmt  : uint8_t { F_8N1 = 0, F_7E1, F_7O1, F_8E1, F_8O1, F_COUNT };
enum OutMode   : uint8_t { MODE_PARSED = 0, MODE_RAW = 1 };

struct SavedConfig {
  uint16_t magic;
  uint8_t  version;
  uint8_t  frame;          // FrameFmt
  uint8_t  mode;           // OutMode
  uint8_t  reserved;
  uint32_t baud;           // 300 .. 115200
  uint16_t telnetPort;     // 1 .. 65535 (not 80)
  uint32_t resendMs;       // 0 or 100 .. 60000
  char     hostname[24];   // [a-z0-9-], <= 23 chars
  char     ip[16];         // blank = DHCP
  char     gw[16];
  char     sn[16];
};

SavedConfig cfg;

static const char *FRAME_NAMES[F_COUNT] = { "8N1", "7E1", "7O1", "8E1", "8O1" };
static const SerialConfig FRAME_SERIAL[F_COUNT] = { SERIAL_8N1, SERIAL_7E1, SERIAL_7O1, SERIAL_8E1, SERIAL_8O1 };

/**************************************************************
 *                  GLOBAL RUNTIME STATE
 **************************************************************/
WiFiServer *telnetServer = nullptr;
WiFiClient  telnetClients[MAX_CLIENTS];
ESP8266WebServer http(80);

// Authoritative reading record (shared by all interfaces)
struct Reading {
  bool     have;           // at least one valid reading received
  float    value;
  uint8_t  decimals;       // as sent by the instrument
  char     unit[4];
  uint32_t lastValidMs;    // reception time of last valid line (freshness)
} rec = { false, 0.0f, 2, "kg", 0 };

float    lastBroadcastValue = NAN;
bool     broadcastPending   = false;
bool     staleAnnounced     = false;
uint32_t lastTxMs           = 0;

// Diagnostics (exposed in JSON)
uint32_t uartOverflows = 0;
uint32_t linesOk = 0, linesBad = 0, linesTooLong = 0, gateSkips = 0;

// Wi-Fi outage measurement (exposed in JSON): time from link loss to new IP address
WiFiEventHandler onDisc, onGotIp;
uint32_t outageStartMs = 0, lastOutageMs = 0, wifiReconnects = 0;

// Wi-Fi supervision / button
int      wifiFailCount   = 0;
uint32_t lastWifiCheck   = 0;
uint32_t buttonDownSince = 0;
bool     buttonWasDown   = false;
bool     shouldSaveConfig = false;

#if DEBUG_LOG
#define DBG(x) Serial1.println(x)
#else
#define DBG(x) do {} while (0)
#endif

/*======================== BEGIN PURE PARSER (host-testable) ========================*/
/*  No Arduino dependencies between these markers.                                   */

// Result of parsing one framed line
struct ParseResult {
  bool    ok;
  float   value;
  uint8_t decimals;
  char    unit[4];
};

// Protocol-tolerant weight parser.
//  - finds the first sign or digit
//  - accepts a sign separated from the digits by spaces ("+   12.50")
//  - accumulates digits and one decimal point; needs >= 1 digit
//  - no exponent notation
//  - if a candidate has no digits (e.g. bare "-"), keeps scanning
//  - optional unit token (up to 3 letters) after the number
//  - validation: finite and |value| <= maxAbs
static ParseResult parseWeightLine(const char *s, float maxAbs) {
  ParseResult r; r.ok = false; r.value = 0; r.decimals = 0; r.unit[0] = '\0';
  const char *p = s;
  while (*p) {
    if (!(*p == '+' || *p == '-' || (*p >= '0' && *p <= '9'))) { p++; continue; }
    const char *start = p;
    char  buf[24]; int n = 0;
    if (*p == '+' || *p == '-') {
      buf[n++] = *p++;
      while (*p == ' ') p++;                       // sign separated by spaces
    }
    int digits = 0, dec = 0; bool dot = false;
    while (*p && n < (int)sizeof(buf) - 1) {
      if (*p >= '0' && *p <= '9') { buf[n++] = *p++; digits++; if (dot) dec++; }
      else if (*p == '.' && !dot) { buf[n++] = *p++; dot = true; }
      else break;
    }
    buf[n] = '\0';
    if (digits == 0) { p = start + 1; continue; } // bare status flag -> keep scanning
    char *end = nullptr;
    double v = strtod(buf, &end);
    if (!isfinite(v) || fabs(v) > maxAbs) return r; // implausible (e.g. wrong baud)
    // optional unit
    while (*p == ' ') p++;
    int u = 0;
    while (u < 3 && ((*p >= 'a' && *p <= 'z') || (*p >= 'A' && *p <= 'Z'))) { r.unit[u++] = (char)tolower(*p); p++; }
    r.unit[u] = '\0';
    r.ok = true; r.value = (float)v; r.decimals = (uint8_t)(dec > 4 ? 4 : dec);
    return r;
  }
  return r;
}

// CR/LF line framer with a fixed buffer. Over-length lines are discarded
// completely (nothing is emitted until the next terminator).
struct LineFramer {
  char buf[LINE_BUF];
  int  len;
  bool discarding;
};

// Feed one byte. Returns 1 when a complete line is in f->buf,
// -1 when an over-length line was just discarded, 0 otherwise.
static int framerPush(LineFramer *f, char c) {
  if (c == '\r' || c == '\n') {
    if (f->discarding) { f->discarding = false; f->len = 0; return -1; }
    if (f->len == 0) return 0;                    // empty line / CRLF pair
    f->buf[f->len] = '\0';
    f->len = 0;
    return 1;
  }
  if (f->discarding) return 0;
  if (f->len < LINE_BUF - 1) { f->buf[f->len++] = c; return 0; }
  f->discarding = true;                           // too long: drop until terminator
  f->len = 0;
  return 0;
}
/*======================== END PURE PARSER ========================*/

LineFramer framer = { {0}, 0, false };

/**************************************************************
 *              CONFIGURATION: DEFAULTS / VALIDATION
 **************************************************************/
static void copyTerminated(char *dst, const char *src, size_t n) {
  strncpy(dst, src ? src : "", n - 1);
  dst[n - 1] = '\0';
}

static void sanitizeHostname(char *h) {
  char out[24]; int j = 0;
  for (int i = 0; h[i] && j < 23; i++) {
    char c = tolower((unsigned char)h[i]);
    if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-') out[j++] = c;
  }
  out[j] = '\0';
  if (j == 0) strcpy(out, "scale-bridge");
  strcpy(h, out);
}

static void sanitizeIp(char *s) {
  IPAddress a;
  if (s[0] && !a.fromString(s)) s[0] = '\0';      // invalid -> blank (DHCP)
}

static void setDefaults() {
  memset(&cfg, 0, sizeof(cfg));
  cfg.magic = CFG_MAGIC; cfg.version = CFG_VERSION;
  cfg.frame = F_8N1; cfg.mode = MODE_PARSED;
  cfg.baud = 4800; cfg.telnetPort = 2323; cfg.resendMs = 1000;
  strcpy(cfg.hostname, "scale-bridge");
}

// Every field is checked so that a corrupted record never reaches operation.
static void validateConfig() {
  if (cfg.baud < 300)    cfg.baud = 300;
  if (cfg.baud > 115200) cfg.baud = 115200;
  if (cfg.frame >= F_COUNT) cfg.frame = F_8N1;
  if (cfg.mode > MODE_RAW)  cfg.mode  = MODE_PARSED;
  if (cfg.telnetPort == 0 || cfg.telnetPort == 80) cfg.telnetPort = 2323;
  if (cfg.resendMs != 0 && cfg.resendMs < 100) cfg.resendMs = 100;
  if (cfg.resendMs > 60000) cfg.resendMs = 60000;
  cfg.hostname[sizeof(cfg.hostname) - 1] = '\0'; sanitizeHostname(cfg.hostname);
  cfg.ip[15] = '\0'; cfg.gw[15] = '\0'; cfg.sn[15] = '\0';
  sanitizeIp(cfg.ip); sanitizeIp(cfg.gw); sanitizeIp(cfg.sn);
}

static void loadConfig() {
  EEPROM.begin(EEPROM_SIZE);
  EEPROM.get(0, cfg);
  if (cfg.magic != CFG_MAGIC || cfg.version != CFG_VERSION) {
    DBG("No valid config record -> defaults");
    setDefaults();
  }
  validateConfig();
}

static void saveConfig() {
  cfg.magic = CFG_MAGIC; cfg.version = CFG_VERSION;
  validateConfig();
  EEPROM.put(0, cfg);
  EEPROM.commit();
  DBG("Config saved");
}

// Static addressing: IP set -> static; blank gateway -> x.x.x.1; blank mask -> /24.
static bool staticConfig(IPAddress &ip, IPAddress &gw, IPAddress &sn) {
  if (!cfg.ip[0] || !ip.fromString(cfg.ip)) return false;
  if (!cfg.gw[0] || !gw.fromString(cfg.gw)) gw = IPAddress(ip[0], ip[1], ip[2], 1);
  if (!cfg.sn[0] || !sn.fromString(cfg.sn)) sn = IPAddress(255, 255, 255, 0);
  return true;
}

/**************************************************************
 *              PROVISIONING PORTAL (WiFiManager)
 **************************************************************/
static void onSave() { shouldSaveConfig = true; }

// Runs the WPA2 portal with the 9 application parameters.
// blockingEntry = true  -> startConfigPortal (button / failover)
// blockingEntry = false -> autoConnect       (normal boot)
// Returns true if Wi-Fi is connected afterwards.
static bool runPortal(bool forcePortal) {
  WiFiManager wm;
  char sBaud[8], sFrame[4], sMode[8], sPort[6], sResend[8];
  snprintf(sBaud, sizeof(sBaud), "%lu", (unsigned long)cfg.baud);
  snprintf(sFrame, sizeof(sFrame), "%s", FRAME_NAMES[cfg.frame]);
  snprintf(sMode, sizeof(sMode), "%s", cfg.mode == MODE_RAW ? "raw" : "parsed");
  snprintf(sPort, sizeof(sPort), "%u", cfg.telnetPort);
  snprintf(sResend, sizeof(sResend), "%lu", (unsigned long)cfg.resendMs);

  WiFiManagerParameter pHost  ("host",  "Device hostname (a-z 0-9 -)", cfg.hostname, 23);
  WiFiManagerParameter pBaud  ("baud",  "Scale baud rate (300-115200)", sBaud, 7);
  WiFiManagerParameter pFrame ("frame", "Serial format (8N1 / 7E1 / 7O1 / 8E1 / 8O1)", sFrame, 3);
  WiFiManagerParameter pMode  ("mode",  "Telnet output (parsed / raw pass-through)", sMode, 6);
  WiFiManagerParameter pPort  ("port",  "Telnet port", sPort, 5);
  WiFiManagerParameter pResend("resend","Resend interval ms (0 = off, >= 100)", sResend, 6);
  WiFiManagerParameter pIp    ("ip",    "Static IP (blank = DHCP)", cfg.ip, 15);
  WiFiManagerParameter pGw    ("gw",    "Gateway, also DNS (blank = auto, x.x.x.1)", cfg.gw, 15);
  WiFiManagerParameter pSn    ("sn",    "Subnet mask (blank = 255.255.255.0)", cfg.sn, 15);
  WiFiManagerParameter *params[] = { &pHost, &pBaud, &pFrame, &pMode, &pPort, &pResend, &pIp, &pGw, &pSn };
  for (auto *p : params) wm.addParameter(p);

  wm.setSaveConfigCallback(onSave);
  wm.setSaveParamsCallback(onSave);
  wm.setBreakAfterConfig(true);                  // keep parameters even if Wi-Fi join fails
  wm.setConfigPortalTimeout(PORTAL_TIMEOUT_S);   // close after 300 s inactivity
  wm.setHostname(cfg.hostname);
  wm.setTitle("Scale Bridge");
  wm.setClass("invert");                         // dark portal theme

  IPAddress ip, gw, sn;
  if (staticConfig(ip, gw, sn))
    wm.setSTAStaticIPConfig(ip, gw, sn, gw);     // static address before association, gateway as DNS

  char apName[32];
  snprintf(apName, sizeof(apName), "%s-setup", cfg.hostname);   // WPA2 AP named after the device
  bool connected = forcePortal ? wm.startConfigPortal(apName, PORTAL_PASSWORD)
                               : wm.autoConnect(apName, PORTAL_PASSWORD);

  if (shouldSaveConfig) {
    cfg.baud       = strtoul(pBaud.getValue(), nullptr, 10);
    cfg.frame      = F_8N1;
    for (int i = 0; i < F_COUNT; i++) if (strcasecmp(pFrame.getValue(), FRAME_NAMES[i]) == 0) cfg.frame = i;
    cfg.mode       = (strcasecmp(pMode.getValue(), "raw") == 0) ? MODE_RAW : MODE_PARSED;
    unsigned long port = strtoul(pPort.getValue(), nullptr, 10);
    cfg.telnetPort = (port >= 1 && port <= 65535) ? (uint16_t)port : 2323;
    cfg.resendMs   = strtoul(pResend.getValue(), nullptr, 10);
    copyTerminated(cfg.hostname, pHost.getValue(), sizeof(cfg.hostname));
    copyTerminated(cfg.ip, pIp.getValue(), sizeof(cfg.ip));
    copyTerminated(cfg.gw, pGw.getValue(), sizeof(cfg.gw));
    copyTerminated(cfg.sn, pSn.getValue(), sizeof(cfg.sn));
    saveConfig();                                // validated before it is persisted
    DBG("Restarting to apply configuration");
    delay(300);
    ESP.restart();
  }
  return connected;
}

// The portal and the HTTP server both need port 80.
static void enterPortalAndRestart() {
  http.stop();
  if (telnetServer) telnetServer->stop();
  runPortal(true);
  delay(300);
  ESP.restart();                                 // always leave the portal via restart
}

/**************************************************************
 *              TELNET: WRITABILITY-GATED SEND
 **************************************************************/
// Send to one client without ever blocking the loop.
// Gate: write only if the TCP send buffer can take the whole line now
// (availableForWrite = free lwIP send-buffer space); then write() copies
// the data and returns at once. Otherwise the client is skipped.
static void sendToClient(WiFiClient &c, const uint8_t *data, size_t len) {
  if (!c || !c.connected()) return;
#if WRITABILITY_GATE
  if (c.availableForWrite() < (int)len) { gateSkips++; return; } // stalled peer: skip it this round
  c.write(data, len);
#else
  c.write(data, len);                              // core default: may wait up to 5 s per write
#endif
}

static void broadcast(const uint8_t *data, size_t len) {
  for (int i = 0; i < MAX_CLIENTS; i++) sendToClient(telnetClients[i], data, len);
}

static bool isStale(uint32_t now) {
  return rec.have && (now - rec.lastValidMs > STALE_MS);   // rollover-safe
}

static int formatReading(char *out, size_t n, uint32_t now) {
  return snprintf(out, n, "Current Weight: %.*f %s%s\r\n",
                  rec.decimals, rec.value, rec.unit[0] ? rec.unit : "kg",
                  isStale(now) ? " [STALE]" : "");
}

/**************************************************************
 *              TELNET: CLIENT SLOTS
 **************************************************************/
static void cleanupClients() {
  for (int i = 0; i < MAX_CLIENTS; i++)
    if (telnetClients[i] && !telnetClients[i].connected()) telnetClients[i].stop();
}

static void acceptClients() {
  if (!telnetServer || !telnetServer->hasClient()) return;
  WiFiClient nc = telnetServer->accept();
  for (int i = 0; i < MAX_CLIENTS; i++) {
    if (!telnetClients[i] || !telnetClients[i].connected()) {
      telnetClients[i] = nc;
      telnetClients[i].setNoDelay(true);
      telnetClients[i].setSync(false);            // never wait for ACKs
      if (cfg.mode == MODE_PARSED) {               // raw mode adds no text of its own
        char line[96];
        int n = snprintf(line, sizeof(line), "Connected to %s (RS232 scale gateway %s)\r\n", cfg.hostname, FW_VERSION);
        sendToClient(telnetClients[i], (const uint8_t *)line, n);
        if (rec.have) { n = formatReading(line, sizeof(line), millis()); sendToClient(telnetClients[i], (const uint8_t *)line, n); }
      }
      return;
    }
  }
  nc.print("Server full. Try later.\r\n");
  nc.stop();
}

/**************************************************************
 *              UART INTAKE (framer -> parser -> record)
 **************************************************************/
static void handleLine(const char *line) {
  ParseResult r = parseWeightLine(line, MAX_ABS_WEIGHT);
  if (!r.ok) { linesBad++; return; }
  linesOk++;
  uint32_t now = millis();
  rec.lastValidMs = now;                           // freshness: updated by every valid line
  rec.value = r.value;
  rec.decimals = r.decimals;
  if (r.unit[0]) copyTerminated(rec.unit, r.unit, sizeof(rec.unit));
  bool first = !rec.have;
  rec.have = true;
  if (first || isnan(lastBroadcastValue) || fabsf(r.value - lastBroadcastValue) >= CHANGE_EPS || staleAnnounced)
    broadcastPending = true;                       // value changed (or recovered from STALE)
}

static void readScale() {
  uint8_t chunk[128];
  int avail;
  if (Serial.hasOverrun()) uartOverflows++;       // RX ring buffer overflowed since last check
  while ((avail = Serial.available()) > 0) {
    int n = Serial.read(chunk, avail > (int)sizeof(chunk) ? sizeof(chunk) : avail);
    if (n <= 0) break;
    if (cfg.mode == MODE_RAW) broadcast(chunk, n); // byte-exact pass-through
    for (int i = 0; i < n; i++) {
      int res = framerPush(&framer, (char)chunk[i]);
      if (res == 1) handleLine(framer.buf);
      else if (res == -1) linesTooLong++;
    }
  }
}

/**************************************************************
 *              PARSED-MODE BROADCAST + KEEP-ALIVE
 **************************************************************/
static void serviceBroadcast() {
  if (cfg.mode != MODE_PARSED || !rec.have) return;
  uint32_t now = millis();
  bool stale = isStale(now);
  bool doSend = false;
  if (broadcastPending) { doSend = true; staleAnnounced = false; }
  else if (stale && !staleAnnounced) { doSend = true; staleAnnounced = true; }   // announce silence at once
  else if (cfg.resendMs > 0 && now - lastTxMs >= cfg.resendMs) doSend = true;    // keep-alive
  if (!doSend) return;
  char line[64];
  int n = formatReading(line, sizeof(line), now);
  broadcast((const uint8_t *)line, n);
  lastBroadcastValue = rec.value;
  broadcastPending = false;
  lastTxMs = now;
}

/**************************************************************
 *              HTTP: JSON API + DASHBOARD
 **************************************************************/
static const char DASHBOARD[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Scale Bridge</title><style>
*{box-sizing:border-box}body{margin:0;background:#111214;color:#eee;font-family:ui-monospace,Menlo,Consolas,monospace;display:flex;flex-direction:column;min-height:100vh}
header{display:flex;justify-content:space-between;align-items:center;padding:14px 18px;border-bottom:2px solid #eee;letter-spacing:4px;font-size:13px}
#s{border:1px solid #eee;padding:3px 9px;letter-spacing:2px;font-size:11px}
.STALE{color:#f5a623;border-color:#f5a623!important}.OFFLINE{color:#ff5252;border-color:#ff5252!important}.WAITING{color:#999;border-color:#999!important}
main{flex:1;display:flex;flex-direction:column;align-items:center;justify-content:center}
#v{font-size:64px;letter-spacing:6px}#u{margin-top:6px;color:#999;letter-spacing:6px;font-size:14px}
footer{display:grid;grid-template-columns:1fr 1fr;gap:14px;padding:16px;border-top:1px solid #333;text-align:center;font-size:12px}
footer b{display:block;color:#777;font-weight:400;font-size:9px;letter-spacing:3px;margin-bottom:4px}</style></head><body>
<header><span>SCALE BRIDGE</span><span id="s" class="WAITING">WAITING</span></header>
<main><div id="v">--</div><div id="u"></div></main>
<footer><div><b>HOST</b><span id="h">-</span></div><div><b>SIGNAL</b><span id="r">-</span></div>
<div><b>UPTIME</b><span id="t">-</span></div><div><b>LAST READING</b><span id="a">-</span></div></footer>
<script>
const $=i=>document.getElementById(i);
function st(x){$('s').className=x;$('s').textContent=x;}
function dur(ms){const s=Math.floor(ms/1000);return s<60?s+'s':s<3600?Math.floor(s/60)+'m':Math.floor(s/3600)+'h';}
async function poll(){const ac=new AbortController();const to=setTimeout(()=>ac.abort(),1500);
try{const j=await(await fetch('/weight',{signal:ac.signal,cache:'no-store'})).json();
$('h').textContent=j.hostname;$('r').textContent=j.rssi+' dBm';$('t').textContent=dur(j.uptime_ms);
if(!j.valid){$('v').textContent='--';$('u').textContent='';$('a').textContent='-';st('WAITING');}
else{$('v').textContent=j.value.toFixed(j.decimals);$('u').textContent=j.unit.toUpperCase();
$('a').textContent=j.age_ms<1000?'now':dur(j.age_ms)+' ago';st(j.stale?'STALE':'LIVE');}}
catch(e){st('OFFLINE');}
finally{clearTimeout(to);setTimeout(poll,500);}}
poll();
</script></body></html>)HTML";

static void handleWeight() {
  uint32_t now = millis();
  char json[512];
  if (rec.have) {
    snprintf(json, sizeof(json),
      "{\"valid\":true,\"value\":%.*f,\"decimals\":%u,\"unit\":\"%s\",\"stale\":%s,\"age_ms\":%lu,"
      "\"hostname\":\"%s\",\"rssi\":%d,\"uptime_ms\":%lu,\"mode\":\"%s\","
      "\"lines_ok\":%lu,\"lines_bad\":%lu,\"lines_too_long\":%lu,\"uart_overflows\":%lu,\"gate_skips\":%lu,"
      "\"free_heap\":%lu,\"wifi_reconnects\":%lu,\"last_outage_ms\":%lu}",
      rec.decimals, rec.value, rec.decimals, rec.unit[0] ? rec.unit : "kg", isStale(now) ? "true" : "false",
      (unsigned long)(now - rec.lastValidMs), cfg.hostname, WiFi.RSSI(), (unsigned long)now,
      cfg.mode == MODE_RAW ? "raw" : "parsed",
      (unsigned long)linesOk, (unsigned long)linesBad, (unsigned long)linesTooLong,
      (unsigned long)uartOverflows, (unsigned long)gateSkips,
      (unsigned long)ESP.getFreeHeap(), (unsigned long)wifiReconnects, (unsigned long)lastOutageMs);
  } else {
    snprintf(json, sizeof(json),
      "{\"valid\":false,\"value\":null,\"stale\":false,\"age_ms\":null,\"hostname\":\"%s\",\"rssi\":%d,"
      "\"uptime_ms\":%lu,\"mode\":\"%s\",\"lines_ok\":%lu,\"lines_bad\":%lu,\"lines_too_long\":%lu,"
      "\"uart_overflows\":%lu,\"gate_skips\":%lu,\"free_heap\":%lu,\"wifi_reconnects\":%lu,\"last_outage_ms\":%lu}",
      cfg.hostname, WiFi.RSSI(), (unsigned long)now, cfg.mode == MODE_RAW ? "raw" : "parsed",
      (unsigned long)linesOk, (unsigned long)linesBad, (unsigned long)linesTooLong,
      (unsigned long)uartOverflows, (unsigned long)gateSkips,
      (unsigned long)ESP.getFreeHeap(), (unsigned long)wifiReconnects, (unsigned long)lastOutageMs);
  }
  http.sendHeader("Access-Control-Allow-Origin", "*");
  http.sendHeader("Cache-Control", "no-store");
  http.send(200, "application/json", json);
}

static void handleRoot() {
  http.send_P(200, "text/html", DASHBOARD);
}

/**************************************************************
 *              WI-FI SUPERVISION (non-blocking)
 **************************************************************/
static void superviseWiFi() {
  uint32_t now = millis();
  if (now - lastWifiCheck < WIFI_CHECK_MS) return;
  lastWifiCheck = now;
  if (WiFi.status() == WL_CONNECTED) { wifiFailCount = 0; return; }
  wifiFailCount++;
  DBG(String("Wi-Fi lost, check ") + wifiFailCount);
  WiFi.reconnect();                                // asynchronous, no delay
  if (wifiFailCount >= WIFI_FAIL_THRESHOLD) {
    DBG("Wi-Fi failover -> portal");
    enterPortalAndRestart();
  }
}

/**************************************************************
 *              RUNTIME CONFIG BUTTON
 **************************************************************/
static void checkButton() {
  bool down = digitalRead(CONFIG_BUTTON_PIN) == LOW;
  uint32_t now = millis();
  if (down && !buttonWasDown) buttonDownSince = now;
  if (down && now - buttonDownSince > BUTTON_LONGPRESS_MS) {
    DBG("Long press -> portal");
    enterPortalAndRestart();
  }
  buttonWasDown = down;
}

/**************************************************************
 *                        SETUP
 **************************************************************/
void setup() {
#if DEBUG_LOG
  Serial1.begin(115200);                           // GPIO2, TX only
#endif
  pinMode(CONFIG_BUTTON_PIN, INPUT_PULLUP);

  loadConfig();
  DBG(String("Firmware ") + FW_VERSION + "  host=" + cfg.hostname + "  baud=" + cfg.baud +
      " " + FRAME_NAMES[cfg.frame] + "  mode=" + (cfg.mode ? "raw" : "parsed") +
      "  port=" + cfg.telnetPort + "  resend=" + cfg.resendMs);

  // Boot-time portal entry: GPIO0 cannot be held through reset on the ESP8266
  // (it selects the ROM download mode), so a press within 2 s after power-up is used.
  bool forcePortal = false;
  uint32_t t0 = millis();
  while (millis() - t0 < BOOT_WINDOW_MS) {
    if (digitalRead(CONFIG_BUTTON_PIN) == LOW) { forcePortal = true; break; }
    delay(10);
  }
  if (forcePortal) DBG("Button pressed after power-up -> portal");

  WiFi.mode(WIFI_STA);
  WiFi.hostname(cfg.hostname);
  if (!runPortal(forcePortal)) {
    DBG("No Wi-Fi after portal -> restart");
    delay(300);
    ESP.restart();
  }
  if (forcePortal) { delay(300); ESP.restart(); }  // forced portal is always left via restart

  onDisc = WiFi.onStationModeDisconnected([](const WiFiEventStationModeDisconnected &) {
    if (!outageStartMs) outageStartMs = millis() | 1;
  });
  onGotIp = WiFi.onStationModeGotIP([](const WiFiEventStationModeGotIP &) {
    if (outageStartMs) { lastOutageMs = millis() - outageStartMs; outageStartMs = 0; wifiReconnects++; }
  });

  WiFi.setSleepMode(WIFI_NONE_SLEEP);              // modem sleep off: lower, steadier latency
  WiFi.setAutoReconnect(true);

  // Scale UART (UART0: GPIO3 RX, GPIO1 TX)
  Serial.setRxBufferSize(UART_RX_BUFFER);
  Serial.begin(cfg.baud, FRAME_SERIAL[cfg.frame]);
  while (Serial.available()) Serial.read();        // drop anything received during boot

  // Telnet
  telnetServer = new WiFiServer(cfg.telnetPort);
  telnetServer->begin();
  telnetServer->setNoDelay(true);

  // HTTP
  http.on("/", HTTP_GET, handleRoot);
  http.on("/weight", HTTP_GET, handleWeight);
  http.onNotFound([]() { http.send(404, "text/plain", "not found"); });
  http.begin();

  // mDNS
  if (MDNS.begin(cfg.hostname)) {
    MDNS.addService("http", "tcp", 80);
    MDNS.addService("telnet", "tcp", cfg.telnetPort);
  }

  DBG(String("Ready: ") + WiFi.localIP().toString() + "  http://" + cfg.hostname + ".local/");
}

/**************************************************************
 *                        MAIN LOOP
 *  All services are non-blocking in normal operation; the only
 *  blocking state is the configuration portal (left via restart).
 **************************************************************/
void loop() {
  superviseWiFi();
  cleanupClients();
  acceptClients();
  http.handleClient();
  readScale();
  checkButton();
  serviceBroadcast();
  MDNS.update();
}
