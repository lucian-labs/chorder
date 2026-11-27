// chorder_host — S3 #A of the chorder pair.
//
// The ESP32-S3 has one USB OTG controller, so one board can't both read a
// keyboard and be one. This board is the USB HOST: any keyboard plugs into
// its native USB port (via OTG adapter), it reads boot-protocol HID reports
// and forwards them raw over UART to chorder_device (S3 #B), which runs the
// chord engine and enumerates as HID + MIDI to the computer.
//
// Debug log  : Serial  (UART0 → CH343 "COM" port, 115200) — frames mirrored here too
// Link to #B : Serial1 (TX GPIO17 → #B RX, RX GPIO18 ← #B TX, 921600)
//   frame = 0xA5, len, addr, iface, report[len-2]   (len = 10 for boot kbd)
//
// Board: YD-ESP32-S3-style N8R8 with two USB-C ports. The OTG port only
// powers the keyboard if its VBUS is fed — bridge the "USB-OTG" solder pads
// (or feed 5V) or the keyboard stays dark.
//
// Build: USBMode=hwcdc, CDCOnBoot=default (TinyUSB must not own the port).
//
// Choppa direct mode: with WiFi creds in secrets.h the host also plays
// WaveLoop Choppa (iOS, Settings › REMOTE · OSC on) over OSC/UDP 9108. It finds
// the phone from Choppa's announce on 9099 or a /ping reply on 9109; until
// then it broadcasts. Default keys: W E R T / S D F G / X C V B → pads 1-12 ·
// hold esc q caps a → banks 1-4 · shift ping · z rev · ctrl -12 · alt+pad punch ·
// hold space = fx mode: W S X delay, E D C reverb, R F V crush, T G B filter.

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Preferences.h>
#include "usb/usb_host.h"
#include "chorder_types.h"
#if __has_include("secrets.h")
#include "secrets.h"
#endif

static const uint32_t LINK_BAUD = 921600;
static const int LINK_TX = 17;
static const int LINK_RX = 18;
static const uint8_t FRAME_HEAD = 0xA5;
static const int MAX_KBDS = 8;

struct Prof;

struct Kbd {
  bool used;
  bool gone;
  usb_device_handle_t dev;
  uint8_t addr;
  uint8_t iface;
  uint8_t alt;
  uint8_t ep;
  uint16_t mps;
  usb_transfer_t* ctrl;
  usb_transfer_t* in;
  volatile bool ctrlBusy;
  volatile bool inBusy;
  uint8_t stage;
  uint8_t prev[8];
  Prof* prof;
  // the keyboard itself, for ⌘ + 1-4 page switching
  uint32_t baseId;
  uint16_t vid, pid;
  uint8_t page;
  char baseName[32];
};

static usb_host_client_handle_t client;
static Kbd kbds[MAX_KBDS];
static QueueHandle_t newAddrQ;
static QueueHandle_t goneQ;

// ── link ─────────────────────────────────────────────────────────────────
// Frames go to #B on Serial1 and are mirrored onto the USB serial log so the
// brototype chorder page can read them over WebSerial. Log text is ASCII, so
// 0xA5 never appears in it and the page can split frames from text.
static void sendFrame(const Kbd& k, const uint8_t* report, uint8_t n) {
  uint8_t head[4] = {FRAME_HEAD, (uint8_t)(n + 2), k.addr, k.iface};
  Serial1.write(head, sizeof(head));
  Serial1.write(report, n);
  Serial.write(head, sizeof(head));
  Serial.write(report, n);
}

static bool inReport(const uint8_t* r, uint8_t code) {
  for (int i = 2; i < 8; i++) {
    if (r[i] == code) return true;
  }
  return false;
}

static void logDiff(Kbd& k, const uint8_t* r) {
  if (r[0] != k.prev[0]) {
    Serial.printf("kbd %u.%u mods 0x%02X\n", k.addr, k.iface, r[0]);
  }
  for (int i = 2; i < 8; i++) {
    uint8_t c = r[i];
    if (c > 3 && !inReport(k.prev, c)) Serial.printf("kbd %u.%u down 0x%02X\n", k.addr, k.iface, c);
  }
  for (int i = 2; i < 8; i++) {
    uint8_t c = k.prev[i];
    if (c > 3 && !inReport(r, c)) Serial.printf("kbd %u.%u up   0x%02X\n", k.addr, k.iface, c);
  }
}

// ── choppa over WiFi ─────────────────────────────────────────────────────
static const uint16_t CHOPPA_PORT = 9108;
static const uint16_t CHOPPA_FEEDBACK = 9109;
static const uint16_t DISCOVERY_PORT = 9099;
static const char* CHOPPA = "/waveloop/choppa";

static WiFiUDP osc;
static WiFiUDP disc;
static IPAddress choppaIP;
static bool choppaKnown = false;
static bool netUp = false;
static uint32_t lastPing = 0;
static uint32_t feedbackAt = 0;  // millis() of the last packet on 9109 (Choppa answers there)

static size_t oscPad(uint8_t* b, size_t n, const char* s) {
  size_t l = strlen(s);
  memcpy(b + n, s, l);
  n += l;
  do { b[n++] = 0; } while (n % 4);
  return n;
}

static void choppaFound(IPAddress ip, const char* how) {
  if (choppaKnown && ip == choppaIP) return;
  choppaIP = ip;
  choppaKnown = true;
  Serial.printf("choppa at %s (%s)\n", ip.toString().c_str(), how);
}

static bool isChoppaPacket(WiFiUDP& u) {
  char buf[64] = {0};
  int len = u.read((uint8_t*)buf, sizeof(buf) - 1);
  u.flush();
  return len > 0 && strncmp(buf, CHOPPA, strlen(CHOPPA)) == 0;
}

// WiFi: networks saved on the S3 (serial `wifi set`, NVS "w1".."w3") are tried
// first, in slot order, then the ones compiled in from secrets.h.
struct Net { const char* ssid; const char* pass; };
#ifdef WIFI_SSID
static const Net NETS[] = {
  {WIFI_SSID, WIFI_PASSWORD},
#ifdef WIFI_SSID2
  {WIFI_SSID2, WIFI_PASSWORD2},
#endif
};
#endif
static const int WNETS = 3;
struct WNet { char ssid[33]; char pass[64]; };
static WNet wnets[WNETS];

static void wnetKey(int i, char* k) { snprintf(k, 4, "w%d", i + 1); }
static void wnetsLoad();  // after prefs is opened (profInit)

static bool wifiTry(int n, const char* ssid, const char* pass) {
  if (!ssid[0]) return false;
  for (int i = 0; i < n; i++) {
    if (WiFi.SSID(i) != ssid) continue;
    Serial.printf("wifi joining %s (ch %d rssi %d)\n", ssid, WiFi.channel(i), WiFi.RSSI(i));
    WiFi.begin(ssid, pass);
    return true;
  }
  return false;
}

// n = networks found by the last scan.
static void wifiJoin(int n) {
  for (const WNet& w : wnets)
    if (wifiTry(n, w.ssid, w.pass)) return;
#ifdef WIFI_SSID
  for (const Net& net : NETS)
    if (wifiTry(n, net.ssid, net.pass)) return;
#endif
  // The S3 is 2.4 GHz only; an iPhone hotspot without Maximize Compatibility is 5 GHz.
  Serial.printf("wifi: none of my networks among %d 2.4 GHz networks (hotspot: Maximize Compatibility)\n", n);
}

static void appStatus();  // after the OSC code

// `wifi` status lines (never the passwords):
//   wifi status <up|down> <ip|-> <rssi> <ssid>   wifi choppa <ip|none>
//   wifi net <slot> <ssid>   wifi builtin <ssid>   wifi end
static void wifiStatus() {
  bool up = WiFi.status() == WL_CONNECTED;
  Serial.printf("wifi status %s %s %d %s\n", up ? "up" : "down", up ? WiFi.localIP().toString().c_str() : "-",
                up ? (int)WiFi.RSSI() : 0, up ? WiFi.SSID().c_str() : "");
  Serial.printf("wifi choppa %s\n", choppaKnown ? choppaIP.toString().c_str() : "none");
  appStatus();
  for (int i = 0; i < WNETS; i++)
    if (wnets[i].ssid[0]) Serial.printf("wifi net %d %s\n", i + 1, wnets[i].ssid);
#ifdef WIFI_SSID
  for (const Net& net : NETS) Serial.printf("wifi builtin %s\n", net.ssid);
#endif
  Serial.println("wifi end");
}

static void wifiJoinNow() {
  int n = WiFi.scanNetworks();
  WiFi.disconnect();
  wifiJoin(n);
  WiFi.scanDelete();
}

static void punchConfirm(const char* what, const char* nonce);  // after the OSC code

// Runs in the USB client task, so all sockets live on one task.
static void choppaPoll() {
  bool up = WiFi.status() == WL_CONNECTED;
  if (up != netUp) {
    netUp = up;
    if (up) {
      Serial.printf("wifi up %s\n", WiFi.localIP().toString().c_str());
      osc.begin(CHOPPA_FEEDBACK);
      disc.begin(DISCOVERY_PORT);
    } else {
      Serial.println("wifi down");
      osc.stop();
      disc.stop();
      choppaKnown = false;  // a new network means finding the phone again
    }
  }
  // Not joined: every 15 s scan (in the background, so keys keep flowing) and
  // join the first network of NETS that is in the air.
  static uint32_t lastScan = 0;
  static bool scanning = false;
  if (!up && !scanning && millis() - lastScan > 15000) {
    lastScan = millis();
    scanning = WiFi.scanNetworks(true) == WIFI_SCAN_RUNNING;
  }
  if (scanning) {
    int n = WiFi.scanComplete();
    if (n == WIFI_SCAN_RUNNING) return;
    scanning = false;
    if (n >= 0 && !up) wifiJoin(n);
    WiFi.scanDelete();
  }
  if (!netUp) return;
  if (disc.parsePacket() > 0) {
    IPAddress from = disc.remoteIP();
    if (isChoppaPacket(disc)) choppaFound(from, "announce");
  }
  // Only Choppa talks to us on 9109 (pong, state, confirm), whatever its
  // address prefix, so anything arriving here names the phone.
  if (osc.parsePacket() > 0) {
    IPAddress from = osc.remoteIP();
    char buf[160] = {0};
    int len = osc.read((uint8_t*)buf, sizeof(buf) - 1);
    osc.flush();
    if (from != WiFi.localIP()) {
      feedbackAt = millis();
      choppaFound(from, "reply");
      Serial.printf("choppa says %s\n", buf);
      // "<prefix>/confirm" ,ss <address> <nonce>: OSC strings pad to 4 bytes
      if (len > 0 && strstr(buf, "/confirm") && !strstr(buf, "/refused")) {
        int i = (strlen(buf) + 4) & ~3;
        if (i < len && buf[i] == ',') {
          int j = i + ((strlen(buf + i) + 4) & ~3);
          int k = j < len ? j + ((strlen(buf + j) + 4) & ~3) : len;
          if (k < len) punchConfirm(buf + j, buf + k);
        }
      }
    }
  }
  if (!choppaKnown && millis() - lastPing > 3000) {
    lastPing = millis();
    uint8_t b[64];
    char addr[48];
    snprintf(addr, sizeof(addr), "%s/ping", CHOPPA);
    size_t n = oscPad(b, 0, addr);
    n = oscPad(b, n, ",");
    osc.beginPacket(WiFi.broadcastIP(), CHOPPA_PORT);
    osc.write(b, n);
    osc.endPacket();
  }
}

// ── keymaps and per-keyboard profiles ────────────────────────────────────
// Keymap: two layers of one action per HID usage (modifiers are usages
// 0xE0-0xE7). Layer 1 is live while an ACT_LAYER key is held (space = fx mode).
// Addresses are Choppa iOS's own (spec §2.15, Choppa 1.13.3 build 264).
//
// Every keyboard gets a profile — keymap + OSC target — keyed by a hash of
// its VID, PID and serial number, so swapping keyboards swaps the mapping and
// the endpoint. A keyboard seen for the first time gets a blank profile (the
// default's target, nothing mapped), saved at once. The profile being edited is the last keyboard
// plugged in or typed on (printed as "editing <id> <name>").
//
// Serial protocol (page → S3):
//   0xA6, count, count × [usage, action | 0x80 for layer 1, arg], sum8
//        → replaces the edited profile's keymap and saves it
//   0xA7 → "profile <id> <vid:pid> <ip|auto|usb> <port> <prefix> <name>" + "keymap <hex uuaaxx ...>"
//   0xA8 <text>\n → command: list · select <id|default> · target <ip|auto|usb> <port> <prefix>
//                   · name <text> · forget <id> · send <slot> [<path> [hold|i n|f x|s text]]
//                   · fire <slot> (test a send) · page <1-4> (the edited keyboard's page; ⌘ + 1-4 on the keyboard)
// NVS (namespace "chorder"): default = "map2" (dense) + "head0"; a device
// profile = "p<id>" (head, u16 count, count × 3 sparse entries); "idx" = ids.
static const char* FX_NAMES[4] = {"delay", "reverb", "crush", "filter"};
static const int MAX_SAVED = 16;
static Prof profs[MAX_KBDS + 1];
static Prof* editing = nullptr;
static uint32_t savedIds[MAX_SAVED];
static Preferences prefs;
static uint8_t blob[sizeof(ProfHead) + 2 + 2 * 256 * 3];

static void keymapDefault(KeyAct map[2][256]) {
  memset(map, 0, sizeof(KeyAct) * 2 * 256);
  // pads 1-12: W E R T / S D F G / X C V B
  static const uint8_t PADS[12] = {0x1a, 0x08, 0x15, 0x17, 0x16, 0x07, 0x09, 0x0a, 0x1b, 0x06, 0x19, 0x05};
  for (int i = 0; i < 12; i++) map[0][PADS[i]] = {ACT_PAD, (uint8_t)(i + 1)};
  // bank chords: esc q caps a → banks 1-4
  static const uint8_t HOLDS[4] = {0x29, 0x14, 0x39, 0x04};
  for (int i = 0; i < 4; i++) map[0][HOLDS[i]] = {ACT_HOLD, (uint8_t)i};
  map[0][0xe1] = map[0][0xe5] = {ACT_FX, FX_PING};    // shift
  map[0][0x1d] = {ACT_FX, FX_REV};                     // z
  map[0][0xe0] = map[0][0xe4] = {ACT_FX, FX_DOWN12};  // ctrl
  map[0][0xe2] = map[0][0xe6] = {ACT_FX, FX_PUNCH};   // alt = record over the pad
  map[0][0x2c] = {ACT_LAYER, 1};                       // space = fx mode
  // fx mode: columns are effects, rows intensity 1-3
  static const uint8_t COLS[4][3] = {{0x1a, 0x16, 0x1b}, {0x08, 0x07, 0x06}, {0x15, 0x09, 0x19}, {0x17, 0x0a, 0x05}};
  for (int fx = 0; fx < 4; fx++)
    for (int lvl = 0; lvl < 3; lvl++) map[1][COLS[fx][lvl]] = {ACT_FXLVL, (uint8_t)(fx << 2 | (lvl + 1))};
}

static void targetDefault(Target& t) {
  memset(&t, 0, sizeof(t));
  t.port = CHOPPA_PORT;
  strlcpy(t.prefix, CHOPPA, sizeof(t.prefix));
}

static void profKey(char* k, uint32_t id) { snprintf(k, 16, "p%08lx", (unsigned long)id); }
static void sendsKey(char* k, uint32_t id) { snprintf(k, 16, "s%08lx", (unsigned long)id); }

static void sendsSave(const Prof& p) {
  char k[16];
  sendsKey(k, p.id);
  prefs.putBytes(k, p.sends, sizeof(p.sends));
}

static void sendsRead(Prof& p) {
  char k[16];
  sendsKey(k, p.id);
  memset(p.sends, 0, sizeof(p.sends));
  if (prefs.getBytesLength(k) == sizeof(p.sends)) prefs.getBytes(k, p.sends, sizeof(p.sends));
  for (auto& s : p.sends) s[SEND_LEN - 1] = 0;
}

static void idxSave() { prefs.putBytes("idx", savedIds, sizeof(savedIds)); }

static void idxAdd(uint32_t id) {
  for (uint32_t s : savedIds) {
    if (s == id) return;
  }
  for (auto& s : savedIds) {
    if (s == 0) { s = id; idxSave(); return; }
  }
  // Full: drop the oldest profile.
  char k[16];
  profKey(k, savedIds[0]);
  prefs.remove(k);
  Serial.printf("profiles full, dropped %08lx\n", (unsigned long)savedIds[0]);
  memmove(savedIds, savedIds + 1, sizeof(uint32_t) * (MAX_SAVED - 1));
  savedIds[MAX_SAVED - 1] = id;
  idxSave();
}

static void profSave(Prof& p) {
  if (p.id == 0) {
    prefs.putBytes("map2", p.map, sizeof(p.map));
    prefs.putBytes("head0", &p.h, sizeof(p.h));
    return;
  }
  memcpy(blob, &p.h, sizeof(ProfHead));
  size_t n = sizeof(ProfHead) + 2;
  uint16_t count = 0;
  for (int l = 0; l < 2; l++)
    for (int u = 0; u < 256; u++) {
      if (p.map[l][u].act == ACT_NONE) continue;
      blob[n++] = u;
      blob[n++] = p.map[l][u].act | (l ? 0x80 : 0);
      blob[n++] = p.map[l][u].arg;
      count++;
    }
  memcpy(blob + sizeof(ProfHead), &count, 2);
  char k[16];
  profKey(k, p.id);
  prefs.putBytes(k, blob, n);
  idxAdd(p.id);
}

// Reads a profile's header (and keymap, when map is given) from NVS.
static bool profRead(uint32_t id, ProfHead& h, KeyAct (*map)[256]) {
  if (id == 0) {
    if (prefs.getBytesLength("head0") == sizeof(ProfHead)) {
      prefs.getBytes("head0", &h, sizeof(ProfHead));
    } else {
      memset(&h, 0, sizeof(h));
      strlcpy(h.name, "default", sizeof(h.name));
      targetDefault(h.tgt);
    }
    if (!map) return true;
    if (prefs.getBytesLength("map2") == sizeof(KeyAct) * 2 * 256) {
      prefs.getBytes("map2", map, sizeof(KeyAct) * 2 * 256);
    } else {
      keymapDefault(map);
    }
    return true;
  }
  char k[16];
  profKey(k, id);
  size_t len = prefs.getBytesLength(k);
  if (len < sizeof(ProfHead) + 2 || len > sizeof(blob)) return false;
  prefs.getBytes(k, blob, len);
  memcpy(&h, blob, sizeof(ProfHead));
  h.name[sizeof(h.name) - 1] = 0;
  h.tgt.prefix[sizeof(h.tgt.prefix) - 1] = 0;
  if (!map) return true;
  uint16_t count;
  memcpy(&count, blob + sizeof(ProfHead), 2);
  memset(map, 0, sizeof(KeyAct) * 2 * 256);
  const uint8_t* e = blob + sizeof(ProfHead) + 2;
  for (int i = 0; i < count && e + 3 <= blob + len; i++, e += 3) {
    uint8_t act = e[1] & 0x7f;
    if (act < ACT_COUNT) map[e[1] >> 7][e[0]] = {act, e[2]};
  }
  return true;
}

static Prof* profFind(uint32_t id) {
  for (auto& p : profs) {
    if (p.used && p.id == id) return &p;
  }
  return nullptr;
}

static Prof* profAlloc(uint32_t id) {
  Prof* p = nullptr;
  for (auto& q : profs) {
    if (!q.used) { p = &q; break; }
  }
  if (!p) {
    for (auto& q : profs) {
      if (q.refs == 0 && q.id != 0 && &q != editing) { p = &q; break; }
    }
  }
  if (!p) return nullptr;
  memset(p, 0, sizeof(Prof));
  p->used = true;
  p->id = id;
  p->bankBeforeHold = -1;
  return p;
}

static Prof* profLoad(uint32_t id) {
  Prof* p = profFind(id);
  if (p) return p;
  p = profAlloc(id);
  if (!p) return nullptr;
  if (!profRead(id, p->h, p->map)) {
    p->used = false;
    return nullptr;
  }
  sendsRead(*p);
  return p;
}

static void setEditing(Prof* p) {
  if (!p || p == editing) return;
  editing = p;
  Serial.printf("editing %08lx %s\n", (unsigned long)p->id, p->h.name);
}

static void targetText(const Target& t, char* out, size_t cap) {
  if (t.ip[0] == 127 && !t.ip[1] && !t.ip[2] && t.ip[3] == 1) {
    strlcpy(out, "usb", cap);
    return;
  }
  if (!t.ip[0] && !t.ip[1] && !t.ip[2] && !t.ip[3]) {
    strlcpy(out, "auto", cap);
    return;
  }
  snprintf(out, cap, "%u.%u.%u.%u", t.ip[0], t.ip[1], t.ip[2], t.ip[3]);
}

static void profDump() {
  Prof& p = *editing;
  char ip[16];
  targetText(p.h.tgt, ip, sizeof(ip));
  Serial.printf("profile %08lx %04X:%04X %s %u %s %s\n", (unsigned long)p.id, p.h.vid, p.h.pid, ip,
                p.h.tgt.port, p.h.tgt.prefix, p.h.name);
  for (int i = 0; i < MAX_SENDS; i++) {
    if (p.sends[i][0]) Serial.printf("send %d %s\n", i, p.sends[i]);
  }
  Serial.print("keymap");
  for (int l = 0; l < 2; l++)
    for (int u = 0; u < 256; u++) {
      if (p.map[l][u].act == ACT_NONE) continue;
      Serial.printf(" %02x%02x%02x", u, p.map[l][u].act | (l ? 0x80 : 0), p.map[l][u].arg);
    }
  Serial.println();
}

static void profList() {
  int n = 1;
  for (uint32_t s : savedIds) n += s != 0;
  Serial.printf("profiles %d\n", n);
  ProfHead h;
  for (int i = -1; i < MAX_SAVED; i++) {
    uint32_t id = i < 0 ? 0 : savedIds[i];
    if (i >= 0 && id == 0) continue;
    if (!profRead(id, h, nullptr)) continue;
    Prof* p = profFind(id);
    Serial.printf("prof %08lx %04X:%04X %d %s\n", (unsigned long)id, h.vid, h.pid, p && p->refs ? 1 : 0, h.name);
  }
  Serial.println("profiles end");
}

static void wnetsLoad() {
  memset(wnets, 0, sizeof(wnets));
  char k[4];
  for (int i = 0; i < WNETS; i++) {
    wnetKey(i, k);
    if (prefs.getBytesLength(k) == sizeof(WNet)) prefs.getBytes(k, &wnets[i], sizeof(WNet));
    wnets[i].ssid[32] = 0;
    wnets[i].pass[63] = 0;
  }
}

static void profInit() {
  prefs.begin("chorder", false);
  memset(savedIds, 0, sizeof(savedIds));
  if (prefs.getBytesLength("idx") == sizeof(savedIds)) prefs.getBytes("idx", savedIds, sizeof(savedIds));
  setEditing(profLoad(0));
}

// A keyboard just enumerated: its saved profile, or a fresh copy of the default.
static Prof* profForDevice(uint32_t id, uint16_t vid, uint16_t pid, const char* name, bool& fresh) {
  fresh = false;
  Prof* p = profLoad(id);
  if (p) return p;
  Prof* d = profLoad(0);
  p = profAlloc(id);
  if (!p) return d;  // no RAM slot left: play on the default
  // A new keyboard (or page) starts blank: nothing mapped, no sends, the
  // default's target, so it does nothing until it is set up from the page.
  memcpy(&p->h, &d->h, sizeof(ProfHead));
  memset(p->map, 0, sizeof(p->map));
  memset(p->sends, 0, sizeof(p->sends));
  sendsSave(*p);
  p->h.vid = vid;
  p->h.pid = pid;
  strlcpy(p->h.name, name, sizeof(p->h.name));
  profSave(*p);
  fresh = true;
  return p;
}

static void switchPage(Kbd* k, uint8_t page);
static void sendSlot(const Prof& p, uint8_t slot, bool down);
static uint32_t pageId(uint32_t base, uint8_t page);

// ── keyboard layouts ─────────────────────────────────────────────────────
// How a keyboard looks, for the web page to draw: one per keyboard (all its
// pages share it), stored in NVS as "l<base id>". Written over serial by the
// page or by an agent, so a new keyboard needs no firmware or page change:
//   layout begin [<rotation 0|90|180|270>]
//   layout key <x> <y> <w> <h> <usage hex|-> [label]   (key units, 0.1 steps)
//   layout end        (saves)        layout clear        layout   (prints it)
// Printed as: layout <base> <rotation> <n>, then "lk x y w h usage|- label" lines, then "layout end".
struct LKey { uint8_t x, y, w, h, u; char cap[7]; };  // tenths of a key; u 0 = sends nothing the S3 sees
static const int LAYOUT_MAX = 128;
static LKey lkeys[LAYOUT_MAX];
static int lN = 0;
static uint8_t lRot = 0;  // quarter turns counter-clockwise
static bool lOpen = false;
static uint8_t lblob[2 + sizeof(LKey) * LAYOUT_MAX];

// The keyboard the edited profile belongs to: its page 1 id.
static uint32_t layoutBase() {
  for (auto& k : kbds)
    if (k.used && !k.gone && k.prof == editing) return k.baseId;
  uint32_t id = editing->id;
  for (uint32_t s : savedIds)
    if (s)
      for (uint8_t n = 1; n < 4; n++)
        if (pageId(s, n) == id) return s;
  return id;
}

static void layoutNvsKey(uint32_t base, char* k) { snprintf(k, 12, "l%08lx", (unsigned long)base); }

static void layoutDump() {
  uint32_t base = layoutBase();
  char k[12];
  layoutNvsKey(base, k);
  size_t len = prefs.getBytesLength(k);
  int n = 0;
  uint8_t rot = 0;
  if (len >= 2 && len <= sizeof(lblob) && prefs.getBytes(k, lblob, len) == len) {
    rot = lblob[0];
    n = min((int)lblob[1], (int)((len - 2) / sizeof(LKey)));
  }
  Serial.printf("layout %08lx %d %d\n", (unsigned long)base, rot * 90, n);
  for (int i = 0; i < n; i++) {
    LKey e;
    memcpy(&e, lblob + 2 + i * sizeof(LKey), sizeof(LKey));
    e.cap[6] = 0;
    char u[4] = "-";
    if (e.u) snprintf(u, sizeof(u), "%02x", e.u);
    Serial.printf("lk %d.%d %d.%d %d.%d %d.%d %s%s%s\n", e.x / 10, e.x % 10, e.y / 10, e.y % 10, e.w / 10, e.w % 10,
                  e.h / 10, e.h % 10, u, e.cap[0] ? " " : "", e.cap);
  }
  Serial.println("layout end");
}

static uint8_t tenths(const char* a, uint8_t dflt) {
  if (!a) return dflt;
  long v = lroundf(atof(a) * 10);
  return v < 0 ? 0 : v > 255 ? 255 : v;
}

static void layoutCommand(char* sub) {
  if (!sub) { layoutDump(); return; }
  if (!strcmp(sub, "begin")) {
    char* r = strtok(nullptr, " ");
    lRot = r ? (atoi(r) / 90) & 3 : 0;
    lN = 0;
    lOpen = true;
    Serial.println("layout open");
    return;
  }
  if (!strcmp(sub, "key")) {  // quiet, so a whole layout streams fast
    if (!lOpen) { Serial.println("layout: send layout begin first"); return; }
    if (lN >= LAYOUT_MAX) { Serial.println("layout: 128 keys at most"); return; }
    char* x = strtok(nullptr, " ");
    char* y = strtok(nullptr, " ");
    char* w = strtok(nullptr, " ");
    char* h = strtok(nullptr, " ");
    char* u = strtok(nullptr, " ");
    char* cap = strtok(nullptr, "");
    if (!u) { Serial.println("layout: key <x> <y> <w> <h> <usage hex|-> [label]"); return; }
    LKey e = {};
    e.x = tenths(x, 0);
    e.y = tenths(y, 0);
    e.w = tenths(w, 10);
    e.h = tenths(h, 10);
    e.u = strcmp(u, "-") ? strtoul(u, nullptr, 16) : 0;
    if (cap) strlcpy(e.cap, cap, sizeof(e.cap));
    lkeys[lN++] = e;
    return;
  }
  uint32_t base = layoutBase();
  char k[12];
  layoutNvsKey(base, k);
  if (!strcmp(sub, "end")) {
    if (!lOpen) { Serial.println("layout: nothing open"); return; }
    lOpen = false;
    lblob[0] = lRot;
    lblob[1] = lN;
    memcpy(lblob + 2, lkeys, lN * sizeof(LKey));
    prefs.putBytes(k, lblob, 2 + lN * sizeof(LKey));
    Serial.printf("layout saved %d keys to %08lx\n", lN, (unsigned long)base);
    layoutDump();
    return;
  }
  if (!strcmp(sub, "clear")) {
    prefs.remove(k);
    Serial.printf("layout cleared %08lx\n", (unsigned long)base);
    return;
  }
  Serial.println("layout: begin | key | end | clear");
}
static void choppaKey(Prof& p, uint8_t u);
static void choppaKeyUp(Prof& p, uint8_t u);

static void command(char* line) {
  char* cmd = strtok(line, " ");
  if (!cmd) return;
  if (!strcmp(cmd, "list")) {
    profList();
    return;
  }
  if (!strcmp(cmd, "layout")) {
    layoutCommand(strtok(nullptr, " "));
    return;
  }
  if (!strcmp(cmd, "wifi")) {
    // wifi | wifi set <1-3> <ssid>\t<password> | wifi forget <1-3> | wifi join
    char* sub = strtok(nullptr, " ");
    if (sub && !strcmp(sub, "join")) {
      wifiJoinNow();
    } else if (sub && (!strcmp(sub, "set") || !strcmp(sub, "forget"))) {
      char* a = strtok(nullptr, " ");
      int i = a ? atoi(a) - 1 : -1;
      if (i < 0 || i >= WNETS) { Serial.println("wifi: slot 1-3"); return; }
      char k[4];
      wnetKey(i, k);
      if (!strcmp(sub, "forget")) {
        memset(&wnets[i], 0, sizeof(WNet));
        prefs.remove(k);
        Serial.printf("wifi forgot %d\n", i + 1);
      } else {
        char* rest = strtok(nullptr, "");
        char* tab = rest ? strchr(rest, '\t') : nullptr;
        if (!rest || !*rest || rest[0] == '\t') { Serial.println("wifi: set <slot> <ssid><TAB><password>"); return; }
        if (tab) *tab = 0;
        WNet w = {};
        strlcpy(w.ssid, rest, sizeof(w.ssid));
        if (tab) strlcpy(w.pass, tab + 1, sizeof(w.pass));
        wnets[i] = w;
        prefs.putBytes(k, &w, sizeof(w));
        Serial.printf("wifi saved %d %s\n", i + 1, w.ssid);
      }
    }
    wifiStatus();
    return;
  }
  if (!strcmp(cmd, "select")) {
    char* a = strtok(nullptr, " ");
    uint32_t id = a && strcmp(a, "default") ? strtoul(a, nullptr, 16) : 0;
    Prof* p = profLoad(id);
    if (!p) { Serial.println("no such profile"); return; }
    setEditing(p);
    profDump();
    return;
  }
  if (!strcmp(cmd, "target")) {
    char* ip = strtok(nullptr, " ");
    char* port = strtok(nullptr, " ");
    char* prefix = strtok(nullptr, " ");
    Target t;
    targetDefault(t);
    if (ip && !strcmp(ip, "usb")) {
      t.ip[0] = 127; t.ip[3] = 1;  // down the cable to relay.py (see wired())
    } else if (ip && strcmp(ip, "auto")) {
      IPAddress a;
      if (!a.fromString(ip)) { Serial.println("target rejected: ip"); return; }
      for (int i = 0; i < 4; i++) t.ip[i] = a[i];
    }
    if (port && atoi(port) > 0 && atoi(port) < 65536) t.port = atoi(port);
    if (prefix && prefix[0] == '/') {
      strlcpy(t.prefix, prefix, sizeof(t.prefix));
      size_t l = strlen(t.prefix);
      while (l > 1 && t.prefix[l - 1] == '/') t.prefix[--l] = 0;
    }
    editing->h.tgt = t;
    profSave(*editing);
    Serial.println("target saved");
    profDump();
    return;
  }
  if (!strcmp(cmd, "key")) {  // key <usage hex> <1|0>: press or release on the edited profile (testing)
    char* a = strtok(nullptr, " ");
    char* d = strtok(nullptr, " ");
    if (!a || !d) return;
    uint8_t u = strtoul(a, nullptr, 16);
    if (atoi(d)) choppaKey(*editing, u);
    else choppaKeyUp(*editing, u);
    return;
  }
  if (!strcmp(cmd, "fire")) {  // test a send slot of the edited profile
    char* a = strtok(nullptr, " ");
    int i = a ? atoi(a) : -1;
    if (i < 0 || i >= MAX_SENDS) return;
    sendSlot(*editing, i, true);
    sendSlot(*editing, i, false);
    return;
  }
  if (!strcmp(cmd, "page")) {
    char* a = strtok(nullptr, " ");
    int n = a ? atoi(a) : 0;
    for (auto& k : kbds) {
      if (k.used && !k.gone && k.prof == editing) {
        switchPage(&k, n - 1);
        profDump();
        return;
      }
    }
    Serial.println("page: type on the keyboard first (no attached keyboard is being edited)");
    return;
  }
  if (!strcmp(cmd, "send")) {
    char* slot = strtok(nullptr, " ");
    char* rest = strtok(nullptr, "");
    int i = slot ? atoi(slot) : -1;
    if (i < 0 || i >= MAX_SENDS) { Serial.println("send rejected: slot"); return; }
    while (rest && *rest == ' ') rest++;
    strlcpy(editing->sends[i], rest ? rest : "", SEND_LEN);
    sendsSave(*editing);
    Serial.printf("send %d saved\n", i);
    profDump();
    return;
  }
  if (!strcmp(cmd, "name")) {
    char* rest = strtok(nullptr, "");
    if (!rest || !*rest) return;
    strlcpy(editing->h.name, rest, sizeof(editing->h.name));
    profSave(*editing);
    Serial.println("name saved");
    profDump();
    return;
  }
  if (!strcmp(cmd, "forget")) {
    char* a = strtok(nullptr, " ");
    uint32_t id = a ? strtoul(a, nullptr, 16) : 0;
    if (id == 0) { Serial.println("the default profile stays"); return; }
    char k[16];
    profKey(k, id);
    prefs.remove(k);
    sendsKey(k, id);
    prefs.remove(k);
    for (auto& s : savedIds) {
      if (s == id) s = 0;
    }
    idxSave();
    Prof* p = profFind(id);
    // An attached keyboard keeps playing it until unplugged.
    if (p && p->refs == 0) {
      if (p == editing) setEditing(profLoad(0));
      p->used = false;
    }
    Serial.printf("forgot %08lx\n", (unsigned long)id);
    return;
  }
  Serial.printf("unknown command %s\n", cmd);
}

// Serial command parser, polled from the USB client task.
static void serialPoll() {
  static uint8_t buf[2 + 3 * 255 + 1];
  static int have = 0;
  static int need = 0;
  static char line[128];
  static int lineLen = -1;  // >= 0 while reading an 0xA8 command
  while (Serial.available()) {
    uint8_t b = Serial.read();
    if (lineLen >= 0) {
      if (b == '\n' || b == '\r') {
        line[lineLen] = 0;
        lineLen = -1;
        command(line);
      } else if (lineLen < (int)sizeof(line) - 1) {
        line[lineLen++] = b;
      }
      continue;
    }
    if (have == 0) {
      if (b == 0xA7) { profDump(); continue; }
      if (b == 0xA8) { lineLen = 0; continue; }
      if (b != 0xA6) continue;
      buf[have++] = b;
      continue;
    }
    buf[have++] = b;
    if (have == 2) need = 2 + 3 * b + 1;
    if (have < 2 || have < need) continue;
    int count = buf[1];
    uint8_t sum = 0;
    for (int i = 0; i < 3 * count; i++) sum += buf[2 + i];
    if (sum != buf[2 + 3 * count]) {
      Serial.println("keymap rejected: checksum");
      have = 0;
      continue;
    }
    Prof& p = *editing;
    memset(p.map, 0, sizeof(p.map));
    for (int i = 0; i < count; i++) {
      const uint8_t* e = buf + 2 + 3 * i;
      uint8_t act = e[1] & 0x7f;
      if (act < ACT_COUNT) p.map[e[1] >> 7][e[0]] = {act, e[2]};
    }
    profSave(p);
    Serial.printf("keymap saved %d keys to %08lx %s\n", count, (unsigned long)p.id, p.h.name);
    have = 0;
  }
}

// ── OSC out ──────────────────────────────────────────────────────────────
static IPAddress targetIP(const Prof& p) {
  const uint8_t* ip = p.h.tgt.ip;
  if (ip[0] || ip[1] || ip[2] || ip[3]) return IPAddress(ip[0], ip[1], ip[2], ip[3]);
  return choppaKnown ? choppaIP : WiFi.broadcastIP();
}

// Target 127.0.0.1 = the computer on the USB serial cable: the packet goes down
// the cable SLIP-framed (OSC 1.1 serial), led by its UDP port, and relay.py on
// the computer sends it to 127.0.0.1:<port>. No WiFi needed.
//   0xC0, SLIP-escaped [port hi, port lo, OSC packet], 0xC0
// Log text is ASCII; 0xA5 key frames come whole, so readers skip them first.
static bool wired(const Prof& p) {
  const uint8_t* ip = p.h.tgt.ip;
  return ip[0] == 127 && ip[1] == 0 && ip[2] == 0 && ip[3] == 1;
}

static bool canSend(const Prof& p) { return netUp || wired(p); }

// ── is the app hearing us? ───────────────────────────────────────────────
// Every 5 s the edited profile's app gets <prefix>/ping at its target. WaveLoop
// apps answer only the host they are paired with, with /pong to port + 1, so an
// answer means the app hears and obeys the S3; silence means it is closed, off
// the network, has REMOTE · OSC off, or is paired with another host (ALLOW).
static WiFiUDP probe;
static uint16_t probeBound = 0;
static bool probeReady = false;
static uint32_t probeId = 0;
static Target probeTgt;
static uint32_t probeSince = 0;
static uint32_t lastAnswer = 0;
static uint32_t lastProbe = 0;

static void appProbe() {
  if (!netUp || !editing) {
    if (probeBound) { probe.stop(); probeBound = 0; }
    probeReady = false;
    return;
  }
  const Prof& p = *editing;
  if (wired(p)) return;
  uint16_t reply = p.h.tgt.port + 1;
  if (!probeReady || probeId != p.id || memcmp(&probeTgt, &p.h.tgt, sizeof(Target))) {
    probeReady = true;
    probeId = p.id;
    probeTgt = p.h.tgt;
    probeSince = millis();
    lastAnswer = 0;
    lastProbe = 0;
    if (probeBound) { probe.stop(); probeBound = 0; }
    if (reply != CHOPPA_FEEDBACK && probe.begin(reply)) probeBound = reply;
  }
  if (reply == CHOPPA_FEEDBACK) {
    if (feedbackAt > probeSince && feedbackAt > lastAnswer) lastAnswer = feedbackAt;
  } else if (probeBound && probe.parsePacket() > 0) {
    probe.flush();
    lastAnswer = millis();
  }
  if (lastProbe && millis() - lastProbe < 5000) return;
  lastProbe = millis();
  char addr[64];
  snprintf(addr, sizeof(addr), "%s/ping", p.h.tgt.prefix);
  uint8_t b[80];
  size_t n = oscPad(b, 0, addr);
  n = oscPad(b, n, ",");
  osc.beginPacket(targetIP(p), p.h.tgt.port);
  osc.write(b, n);
  osc.endPacket();
}

// wifi app <answered s ago | -1 never | wired> <ip:port> <prefix>
static void appStatus() {
  if (!editing) return;
  const Prof& p = *editing;
  if (wired(p)) {
    Serial.printf("wifi app wired usb:%u %s\n", p.h.tgt.port, p.h.tgt.prefix);
    return;
  }
  bool fresh = probeReady && probeId == p.id && lastAnswer;
  long ago = fresh ? (long)((millis() - lastAnswer) / 1000) : -1;
  Serial.printf("wifi app %ld %s:%u %s\n", ago, targetIP(p).toString().c_str(), p.h.tgt.port, p.h.tgt.prefix);
}

static void slipByte(uint8_t c) {
  if (c == 0xC0) { Serial.write(0xDB); Serial.write(0xDC); return; }
  if (c == 0xDB) { Serial.write(0xDB); Serial.write(0xDD); return; }
  Serial.write(c);
}

static void oscPacket(const Prof& p, const uint8_t* b, size_t n, const char* addr, const char* extra) {
  if (wired(p)) {
    Serial.write(0xC0);
    slipByte(p.h.tgt.port >> 8);
    slipByte(p.h.tgt.port & 0xFF);
    for (size_t i = 0; i < n; i++) slipByte(b[i]);
    Serial.write(0xC0);
    Serial.printf("osc usb:%u %s%s\n", p.h.tgt.port, addr, extra);
    return;
  }
  IPAddress to = targetIP(p);
  osc.beginPacket(to, p.h.tgt.port);
  osc.write(b, n);
  osc.endPacket();
  Serial.printf("osc %s:%u %s%s%s\n", to.toString().c_str(), p.h.tgt.port, addr, extra,
                to == WiFi.broadcastIP() ? " (broadcast)" : "");
}

// tag: 0 = no args, 'i' = int, 'f' = float, 's' = string
static void oscTo(const Prof& p, const char* addr, char tag, int32_t iv = 0, const char* sv = nullptr, float fv = 0) {
  if (!canSend(p)) return;
  uint8_t b[192];
  size_t n = oscPad(b, 0, addr);
  if (tag == 'i') {
    n = oscPad(b, n, ",i");
    b[n++] = iv >> 24; b[n++] = iv >> 16; b[n++] = iv >> 8; b[n++] = iv;
  } else if (tag == 'f') {
    n = oscPad(b, n, ",f");
    uint32_t bits;
    memcpy(&bits, &fv, 4);
    b[n++] = bits >> 24; b[n++] = bits >> 16; b[n++] = bits >> 8; b[n++] = bits;
  } else if (tag == 's') {
    n = oscPad(b, n, ",s");
    n = oscPad(b, n, sv);
  } else {
    n = oscPad(b, n, ",");
  }
  oscPacket(p, b, n, addr, "");
}

static void oscSend(const Prof& p, const char* path, char tag, int32_t iv = 0, const char* sv = nullptr, float fv = 0) {
  char addr[96];
  snprintf(addr, sizeof(addr), "%s/%s", p.h.tgt.prefix, path);
  oscTo(p, addr, tag, iv, sv, fv);
}

// Momentary record (ARM or PUNCH held + a pad): /rec/punch is destructive in
// Choppa, so it asks back "/confirm /rec/punch <nonce>" and records only after
// "/confirm <nonce>" within 5 s. The S3 confirms its own punch, asked for in the
// last 2 s, and nothing else. A pad released before the confirm stops right after it.
static Prof* punchProf = nullptr;
static uint32_t punchAt = 0;
static bool punchStop = false;

static void punchConfirm(const char* what, const char* nonce) {
  if (!punchProf || millis() - punchAt > 2000 || strcmp(what, "/rec/punch")) return;
  Prof& p = *punchProf;
  punchProf = nullptr;
  oscSend(p, "confirm", 's', 0, nonce);
  Serial.printf("confirmed %s\n", what);
  if (punchStop) oscSend(p, "rec/stop", 0);
  punchStop = false;
}

// ACT_SEND: one of the profile's own addresses (see MAX_SENDS in chorder_types.h).
static void sendSlot(const Prof& p, uint8_t slot, bool down) {
  if (slot >= MAX_SENDS || !p.sends[slot][0]) return;
  char spec[SEND_LEN];
  strlcpy(spec, p.sends[slot], sizeof(spec));
  char* save = nullptr;
  char* path = strtok_r(spec, " ", &save);
  char* kind = strtok_r(nullptr, " ", &save);
  char* val = strtok_r(nullptr, "", &save);
  if (!path) return;
  bool hold = kind && !strcmp(kind, "hold");
  if (!down && !hold) return;
  char addr[96];
  if (path[0] == '/') strlcpy(addr, path, sizeof(addr));
  else snprintf(addr, sizeof(addr), "%s/%s", p.h.tgt.prefix, path);
  if (hold) oscTo(p, addr, 'i', down ? 1 : 0);
  else if (kind && !strcmp(kind, "i") && val) oscTo(p, addr, 'i', atoi(val));
  else if (kind && !strcmp(kind, "f") && val) oscTo(p, addr, 'f', 0, nullptr, atof(val));
  else if (kind && !strcmp(kind, "s") && val) oscTo(p, addr, 's', 0, val);
  else oscTo(p, addr, 0);
}

// /pad/{n}/play [f semitones, f velocity] — n is 0-based on iOS.
static void padPlay(const Prof& p, int pad1, float semi) {
  if (!canSend(p)) return;
  char addr[96];
  snprintf(addr, sizeof(addr), "%s/pad/%d/play", p.h.tgt.prefix, pad1 - 1);
  uint8_t b[128];
  size_t n = oscPad(b, 0, addr);
  n = oscPad(b, n, ",ff");
  const float args[2] = {semi, 1.0f};
  for (float f : args) {
    uint32_t bits;
    memcpy(&bits, &f, 4);
    b[n++] = bits >> 24; b[n++] = bits >> 16; b[n++] = bits >> 8; b[n++] = bits;
  }
  char extra[8];
  snprintf(extra, sizeof(extra), " %+.0f", semi);
  oscPacket(p, b, n, addr, extra);
}

// Bank chords (ACT_HOLD): hold the key and every pad plays from that bank;
// let go and Choppa goes back to the bank it was on. Tapped alone it
// switches bank for good.
// Pad fx (ACT_FX) held like shift: ping / rev ride Choppa's own momentary
// /hold/ping and /hold/rev; ±12 goes on the pad's /play.
// Fx mode (ACT_LAYER): while held, keys use layer 1 — ACT_FXLVL sets an
// effect to 1/3, 2/3 or full; the same level again turns it off.
static void setBank(Prof& p, int b) {
  if (b == p.curBank) return;
  oscSend(p, "bank", 'i', b);
  p.curBank = b;
}

static void choppaKey(Prof& p, uint8_t u) {
  static const char* MODES[3] = {"perf", "seq", "cfg"};
  KeyAct k = p.map[0][u];
  if (p.layerHeld && p.map[1][u].act != ACT_NONE) k = p.map[1][u];
  p.downAct[u] = k;
  if (k.act != ACT_HOLD) p.tapKey = 0;
  char path[48];
  switch (k.act) {
    case ACT_PAD: {
      if (p.holdN > 0) {
        if (p.bankBeforeHold < 0) p.bankBeforeHold = p.curBank;
        setBank(p, p.map[0][p.holdKeys[p.holdN - 1]].arg & 3);
      }
      if (p.fxHeld[FX_PUNCH] || p.armHeld) {
        // Momentary punch (Choppa 1.13.4+): /pad/{n}/rec 1 records over chop n
        // at once, no ARM or confirm; the pad's release sends 0. FLEX PUNCH on
        // lets it run as long as the pad is held instead of the chop's length.
        p.armUsed = true;
        if (p.recKey) return;  // one take at a time
        p.recKey = u;
        p.recPad = k.arg - 1;
        oscSend(p, "rec/flex-punch", 'i', 1);
        snprintf(path, sizeof(path), "pad/%d/rec", p.recPad);
        oscSend(p, path, 'i', 1);
        return;
      }
      float semi = (p.fxHeld[FX_UP12] ? 12.f : 0.f) - (p.fxHeld[FX_DOWN12] ? 12.f : 0.f);
      padPlay(p, k.arg, semi);
      return;
    }
    case ACT_HOLD:
      if (p.holdN < 6) p.holdKeys[p.holdN++] = u;
      p.tapKey = u;
      return;
    case ACT_FX:
      if (k.arg >= FX_COUNT) return;
      if (p.fxHeld[k.arg]++ == 0) {
        if (k.arg == FX_PING) oscSend(p, "hold/ping", 'i', 1);
        if (k.arg == FX_REV) oscSend(p, "hold/rev", 'i', 1);
      }
      return;
    case ACT_LAYER:
      p.layerHeld++;
      return;
    case ACT_FXLVL: {
      uint8_t fx = (k.arg >> 2) & 3, lvl = k.arg & 3;
      p.fxLevel[fx] = p.fxLevel[fx] == lvl ? 0 : lvl;
      snprintf(path, sizeof(path), "fx/%s", FX_NAMES[fx]);
      oscSend(p, path, 'f', 0, nullptr, p.fxLevel[fx] / 3.0f);
      return;
    }
    case ACT_BANK:
      oscSend(p, "bank", 'i', k.arg & 3);
      p.curBank = k.arg & 3;
      p.bankBeforeHold = -1;
      return;
    case ACT_PLAY: oscSend(p, "transport/play", 'i', 1); return;
    case ACT_STOP: oscSend(p, "pad/stop-all", 0); return;
    case ACT_ARM:  // a tap toggles ARM (on release); held, it makes pads record
      if (p.armHeld++ == 0) p.armUsed = false;
      return;
    case ACT_MODE: snprintf(path, sizeof(path), "mode/%s", MODES[k.arg % 3]); oscSend(p, path, 0); return;
    case ACT_SEND: sendSlot(p, k.arg, true); return;
    default: return;
  }
}

static void choppaKeyUp(Prof& p, uint8_t u) {
  const KeyAct k = p.downAct[u];
  p.downAct[u] = {ACT_NONE, 0};
  if (k.act == ACT_PAD && p.recKey == u) {
    p.recKey = 0;
    char path[24];
    snprintf(path, sizeof(path), "pad/%d/rec", p.recPad);
    oscSend(p, path, 'i', 0);
    return;
  }
  if (k.act == ACT_ARM) {
    if (p.armHeld && --p.armHeld == 0 && !p.armUsed) oscSend(p, "rec/arm", 0);
    return;
  }
  if (k.act == ACT_SEND) {
    sendSlot(p, k.arg, false);
    return;
  }
  if (k.act == ACT_FX) {
    if (k.arg < FX_COUNT && p.fxHeld[k.arg] && --p.fxHeld[k.arg] == 0) {
      if (k.arg == FX_PING) oscSend(p, "hold/ping", 'i', 0);
      if (k.arg == FX_REV) oscSend(p, "hold/rev", 'i', 0);
    }
    return;
  }
  if (k.act == ACT_LAYER) {
    if (p.layerHeld) p.layerHeld--;
    return;
  }
  if (k.act != ACT_HOLD) return;
  for (int i = 0; i < p.holdN; i++) {
    if (p.holdKeys[i] != u) continue;
    memmove(p.holdKeys + i, p.holdKeys + i + 1, p.holdN - i - 1);
    p.holdN--;
    break;
  }
  if (p.tapKey == u) {
    p.tapKey = 0;
    setBank(p, k.arg & 3);
    p.bankBeforeHold = -1;
    return;
  }
  if (p.holdN > 0) return;
  if (p.bankBeforeHold >= 0) setBank(p, p.bankBeforeHold);
  p.bankBeforeHold = -1;
}

static void choppaReport(Prof& p, const uint8_t* prev, const uint8_t* r) {
  for (int bit = 0; bit < 8; bit++) {  // modifiers are usages 0xE0-0xE7
    bool was = prev[0] & (1 << bit), now = r[0] & (1 << bit);
    if (was && !now) choppaKeyUp(p, 0xE0 + bit);
  }
  for (int i = 2; i < 8; i++) {
    if (prev[i] > 3 && !inReport(r, prev[i])) choppaKeyUp(p, prev[i]);
  }
  for (int bit = 0; bit < 8; bit++) {  // modifiers down before keys
    bool was = prev[0] & (1 << bit), now = r[0] & (1 << bit);
    if (!was && now) choppaKey(p, 0xE0 + bit);
  }
  for (int i = 2; i < 8; i++) {
    if (r[i] > 3 && !inReport(prev, r[i])) choppaKey(p, r[i]);
  }
}

// ⌘ (either GUI) + 1-4 newly down → that page's profile. Not passed on.
static int pageChord(const uint8_t* prev, const uint8_t* r) {
  if (!(r[0] & 0x88)) return -1;
  for (int i = 2; i < 8; i++) {
    if (r[i] >= 0x1e && r[i] <= 0x21 && !inReport(prev, r[i])) return r[i] - 0x1e;
  }
  return -1;
}

// ── transfers ────────────────────────────────────────────────────────────
static void inCb(usb_transfer_t* t) {
  Kbd* k = (Kbd*)t->context;
  if (t->status != USB_TRANSFER_STATUS_COMPLETED) {
    k->inBusy = false;
    if (t->status != USB_TRANSFER_STATUS_NO_DEVICE && t->status != USB_TRANSFER_STATUS_CANCELED && !k->gone) {
      k->inBusy = usb_host_transfer_submit(t) == ESP_OK;
    }
    return;
  }
  if (t->actual_num_bytes >= 8) {
    const uint8_t* r = t->data_buffer;
    if (memcmp(r, k->prev, 8) != 0) {
      if (r[2] != 0x01) {  // 0x01 = rollover error, ignore
        logDiff(*k, r);
        sendFrame(*k, r, 8);
        int page = pageChord(k->prev, r);
        if (page >= 0) {
          switchPage(k, page);
        } else {
          setEditing(k->prof);
          choppaReport(*k->prof, k->prev, r);
        }
        memcpy(k->prev, r, 8);
      }
    }
  }
  if (k->gone) {
    k->inBusy = false;
    return;
  }
  k->inBusy = usb_host_transfer_submit(t) == ESP_OK;
}

static void startIn(Kbd* k) {
  k->in->device_handle = k->dev;
  k->in->bEndpointAddress = k->ep;
  k->in->callback = inCb;
  k->in->context = k;
  k->in->num_bytes = k->mps;
  k->inBusy = usb_host_transfer_submit(k->in) == ESP_OK;
  Serial.printf("kbd %u.%u streaming ep 0x%02X mps %u\n", k->addr, k->iface, k->ep, k->mps);
}

static void submitHidRequest(Kbd* k, uint8_t request, uint16_t value) {
  usb_setup_packet_t* s = (usb_setup_packet_t*)k->ctrl->data_buffer;
  s->bmRequestType = 0x21;  // host→device, class, interface
  s->bRequest = request;
  s->wValue = value;
  s->wIndex = k->iface;
  s->wLength = 0;
  k->ctrl->num_bytes = sizeof(usb_setup_packet_t);
  k->ctrlBusy = usb_host_transfer_submit_control(client, k->ctrl) == ESP_OK;
}

// SET_PROTOCOL(boot) → SET_IDLE(0) → start interrupt IN.
// Failures are tolerated: some keyboards stall SET_IDLE and still work.
static void ctrlCb(usb_transfer_t* t) {
  Kbd* k = (Kbd*)t->context;
  k->ctrlBusy = false;
  if (k->gone) return;
  if (k->stage == 0) {
    k->stage = 1;
    submitHidRequest(k, 0x0A, 0);  // SET_IDLE, duration 0
    return;
  }
  if (k->stage == 1) {
    k->stage = 2;
    startIn(k);
  }
}

// ── device lifecycle ─────────────────────────────────────────────────────
static Kbd* freeSlot() {
  for (auto& k : kbds) {
    if (!k.used) return &k;
  }
  return nullptr;
}

static void attachInterface(usb_device_handle_t dev, uint8_t addr, uint8_t iface, uint8_t alt, uint8_t ep, uint16_t mps, Prof* prof) {
  Kbd* k = freeSlot();
  if (!k) {
    Serial.println("no free keyboard slots");
    return;
  }
  if (usb_host_interface_claim(client, dev, iface, alt) != ESP_OK) {
    Serial.printf("claim failed %u.%u\n", addr, iface);
    return;
  }
  memset(k, 0, sizeof(Kbd));
  k->used = true;
  k->dev = dev;
  k->addr = addr;
  k->iface = iface;
  k->alt = alt;
  k->ep = ep;
  k->mps = mps;
  k->prof = prof;
  prof->refs++;
  usb_host_transfer_alloc(64, 0, &k->ctrl);
  usb_host_transfer_alloc(mps < 8 ? 8 : mps, 0, &k->in);
  k->ctrl->device_handle = dev;
  k->ctrl->bEndpointAddress = 0;
  k->ctrl->callback = ctrlCb;
  k->ctrl->context = k;
  submitHidRequest(k, 0x0B, 0);  // SET_PROTOCOL boot
}

static void strDesc(const usb_str_desc_t* d, char* out, size_t cap) {
  size_t n = 0;
  if (d) {
    for (int i = 0; i < (d->bLength - 2) / 2 && n + 1 < cap; i++) {
      uint16_t c = d->wData[i];
      out[n++] = c >= 32 && c < 127 ? c : '?';
    }
  }
  while (n && out[n - 1] == ' ') n--;
  out[n] = 0;
}

static uint32_t fnv(uint32_t h, const void* data, size_t n) {
  const uint8_t* b = (const uint8_t*)data;
  for (size_t i = 0; i < n; i++) h = (h ^ b[i]) * 16777619u;
  return h;
}

// Profile id: FNV-1a of VID, PID and serial number. Two identical keyboards
// without a serial number are told apart by the hub port they sit in.
static uint32_t deviceId(usb_device_handle_t dev, const usb_device_desc_t* dd, char* name, size_t nameCap,
                         char* serial, size_t serialCap) {
  usb_device_info_t info = {};
  usb_host_device_info(dev, &info);
  strDesc(info.str_desc_serial_num, serial, serialCap);
  strDesc(info.str_desc_product, name, nameCap);
  if (!name[0]) strDesc(info.str_desc_manufacturer, name, nameCap);
  if (!name[0]) snprintf(name, nameCap, "%04X:%04X", dd->idVendor, dd->idProduct);
  uint32_t id = fnv(2166136261u, &dd->idVendor, 2);
  id = fnv(id, &dd->idProduct, 2);
  id = fnv(id, serial, strlen(serial));
  if (!serial[0]) {
    for (auto& k : kbds) {
      if (k.used && !k.gone && k.dev != dev && k.baseId == id) {
        id = fnv(id, &info.parent.port_num, 1);
        break;
      }
    }
  }
  if (id == 0) id = 1;  // 0 is the default profile
  Serial.printf("dev %04X:%04X \"%s\" serial \"%s\" id %08lx\n", dd->idVendor, dd->idProduct, name, serial,
                (unsigned long)id);
  return id;
}

// Pages: each keyboard has up to 4 profiles, ⌘ + 1-4 picks one and the
// choice survives a replug ("g<id>" in NVS). Page 0's id is the keyboard's own.
static const int MAX_PAGES = 4;

static uint32_t pageId(uint32_t base, uint8_t page) {
  if (page == 0) return base;
  uint32_t id = fnv(base, &page, 1);
  return id ? id : 1;
}

static void pageKey(char* k, uint32_t base) { snprintf(k, 16, "g%08lx", (unsigned long)base); }

static uint8_t pageLoad(uint32_t base) {
  char k[16];
  pageKey(k, base);
  uint8_t page = prefs.getUChar(k, 0);
  return page < MAX_PAGES ? page : 0;
}

static void pageNameOf(char* out, size_t cap, const char* name, uint8_t page) {
  if (page == 0) strlcpy(out, name, cap);
  else snprintf(out, cap, "%.24s p%u", name, page + 1);
}

static void switchPage(Kbd* k, uint8_t page) {
  if (page >= MAX_PAGES) return;
  const uint32_t id = pageId(k->baseId, page);
  char name[32];
  pageNameOf(name, sizeof(name), k->baseName, page);
  bool fresh;
  Prof* next = profForDevice(id, k->vid, k->pid, name, fresh);
  if (!next || next->id != id) {
    Serial.println("page: no profile slot free");
    return;
  }
  const uint8_t zero[8] = {0};
  for (auto& o : kbds) {  // every interface of this keyboard moves together
    if (!o.used || o.dev != k->dev) continue;
    if (o.prof) {
      choppaReport(*o.prof, o.prev, zero);  // let go of whatever was held
      if (o.prof->refs) o.prof->refs--;
    }
    o.prof = next;
    o.page = page;
    next->refs++;
  }
  char gk[16];
  pageKey(gk, k->baseId);
  prefs.putUChar(gk, page);
  Serial.printf("page %u profile %08lx \"%s\" %s\n", page + 1, (unsigned long)id, next->h.name, fresh ? "new" : "saved");
  setEditing(next);
}

static void openDevice(uint8_t addr) {
  usb_device_handle_t dev;
  if (usb_host_device_open(client, addr, &dev) != ESP_OK) return;

  const usb_device_desc_t* dd;
  usb_host_get_device_descriptor(dev, &dd);
  Serial.printf("dev %u: %04X:%04X class %u\n", addr, dd->idVendor, dd->idProduct, dd->bDeviceClass);
  char name[32], serial[40];
  const uint32_t baseId = deviceId(dev, dd, name, sizeof(name), serial, sizeof(serial));
  const uint8_t page = pageLoad(baseId);
  uint32_t id = pageId(baseId, page);
  char pageName[32];
  pageNameOf(pageName, sizeof(pageName), name, page);
  Prof* prof = nullptr;  // looked up once a boot keyboard interface is found

  const usb_config_desc_t* cfg;
  if (usb_host_get_active_config_descriptor(dev, &cfg) != ESP_OK) {
    usb_host_device_close(client, dev);
    return;
  }

  const uint8_t* p = (const uint8_t*)cfg;
  uint16_t total = cfg->wTotalLength;
  int found = 0;
  uint8_t iface = 0, alt = 0, cls = 0, sub = 0, proto = 0;
  bool taken = false;

  for (uint16_t off = 0; off + 2 <= total && p[off] > 0; off += p[off]) {
    uint8_t type = p[off + 1];
    if (type == USB_B_DESCRIPTOR_TYPE_INTERFACE) {
      const usb_intf_desc_t* d = (const usb_intf_desc_t*)(p + off);
      iface = d->bInterfaceNumber;
      alt = d->bAlternateSetting;
      cls = d->bInterfaceClass;
      sub = d->bInterfaceSubClass;
      proto = d->bInterfaceProtocol;
      taken = false;
      if (cls == USB_CLASS_HID) Serial.printf("  if %u: HID sub %u proto %u\n", iface, sub, proto);
      continue;
    }
    if (type != USB_B_DESCRIPTOR_TYPE_ENDPOINT) continue;
    if (taken || alt != 0 || cls != USB_CLASS_HID || sub != 1 || proto != 1) continue;
    const usb_ep_desc_t* e = (const usb_ep_desc_t*)(p + off);
    bool isIn = e->bEndpointAddress & 0x80;
    bool isIntr = (e->bmAttributes & 0x03) == 0x03;
    if (!isIn || !isIntr) continue;
    if (!prof) {
      bool fresh;
      prof = profForDevice(id, dd->idVendor, dd->idProduct, pageName, fresh);
      Serial.printf("dev %u profile %08lx \"%s\" %s\n", addr, (unsigned long)prof->id, prof->h.name, fresh ? "new" : "saved");
    }
    attachInterface(dev, addr, iface, alt, e->bEndpointAddress, e->wMaxPacketSize & 0x7FF, prof);
    for (auto& k : kbds) {
      if (!k.used || k.dev != dev) continue;
      k.baseId = baseId;
      k.vid = dd->idVendor;
      k.pid = dd->idProduct;
      k.page = page;
      strlcpy(k.baseName, name, sizeof(k.baseName));
    }
    taken = true;
    found++;
  }

  if (found == 0) {
    Serial.printf("dev %u: no boot keyboard interface, ignoring\n", addr);
    usb_host_device_close(client, dev);
  }
}

static void detachDevice(usb_device_handle_t dev) {
  bool any = false;
  for (auto& k : kbds) {
    if (!k.used || k.dev != dev) continue;
    k.gone = true;
    any = true;
    usb_host_endpoint_halt(dev, k.ep);
    usb_host_endpoint_flush(dev, k.ep);
  }
  if (!any) {
    usb_host_device_close(client, dev);
    return;
  }
  // Wait for in-flight transfers to drain before releasing.
  for (int i = 0; i < 100; i++) {
    bool busy = false;
    for (auto& k : kbds) {
      if (k.used && k.dev == dev && (k.inBusy || k.ctrlBusy)) busy = true;
    }
    if (!busy) break;
    usb_host_client_handle_events(client, pdMS_TO_TICKS(10));
  }
  for (auto& k : kbds) {
    if (!k.used || k.dev != dev) continue;
    Serial.printf("kbd %u.%u gone\n", k.addr, k.iface);
    // Release held keys downstream.
    uint8_t zero[8] = {0};
    sendFrame(k, zero, 8);
    if (k.prof) {
      choppaReport(*k.prof, k.prev, zero);  // let go of held pads, fx, banks
      if (k.prof->refs) k.prof->refs--;
    }
    usb_host_transfer_free(k.in);
    usb_host_transfer_free(k.ctrl);
    usb_host_interface_release(client, dev, k.iface);
    k.used = false;
  }
  usb_host_device_close(client, dev);
}

static void clientEventCb(const usb_host_client_event_msg_t* msg, void* arg) {
  if (msg->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {
    uint8_t addr = msg->new_dev.address;
    xQueueSend(newAddrQ, &addr, 0);
    return;
  }
  if (msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {
    usb_device_handle_t dev = msg->dev_gone.dev_hdl;
    xQueueSend(goneQ, &dev, 0);
  }
}

// ── tasks ────────────────────────────────────────────────────────────────
static void libTask(void*) {
  for (;;) {
    uint32_t flags;
    usb_host_lib_handle_events(portMAX_DELAY, &flags);
    if (flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) usb_host_device_free_all();
  }
}

static void clientTask(void*) {
  usb_host_client_config_t cfg = {};
  cfg.is_synchronous = false;
  cfg.max_num_event_msg = 10;
  cfg.async.client_event_callback = clientEventCb;
  cfg.async.callback_arg = nullptr;
  ESP_ERROR_CHECK(usb_host_client_register(&cfg, &client));

  for (;;) {
    usb_host_client_handle_events(client, pdMS_TO_TICKS(5));
    choppaPoll();
    appProbe();
    serialPoll();
    uint8_t addr;
    while (xQueueReceive(newAddrQ, &addr, 0) == pdTRUE) openDevice(addr);
    usb_device_handle_t dev;
    while (xQueueReceive(goneQ, &dev, 0) == pdTRUE) detachDevice(dev);
  }
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(LINK_BAUD, SERIAL_8N1, LINK_RX, LINK_TX);
  delay(200);
  Serial.println("\nchorder_host: USB host up, plug a keyboard into the OTG port");
  profInit();
  wnetsLoad();

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  wifiJoin(WiFi.scanNetworks());
  WiFi.scanDelete();
#ifdef CHOPPA_HOST
  choppaIP.fromString(CHOPPA_HOST);
  choppaKnown = true;
#endif

  newAddrQ = xQueueCreate(8, sizeof(uint8_t));
  goneQ = xQueueCreate(8, sizeof(usb_device_handle_t));

  usb_host_config_t host = {};
  host.skip_phy_setup = false;
  host.intr_flags = ESP_INTR_FLAG_LEVEL1;
  ESP_ERROR_CHECK(usb_host_install(&host));

  xTaskCreatePinnedToCore(libTask, "usb_lib", 4096, nullptr, 2, nullptr, 0);
  xTaskCreatePinnedToCore(clientTask, "usb_client", 6144, nullptr, 3, nullptr, 0);
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}
