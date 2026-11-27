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
#if __has_include("secrets.h")
#include "secrets.h"
#endif

static const uint32_t LINK_BAUD = 921600;
static const int LINK_TX = 17;
static const int LINK_RX = 18;
static const uint8_t FRAME_HEAD = 0xA5;
static const int MAX_KBDS = 8;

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

static size_t oscPad(uint8_t* b, size_t n, const char* s) {
  size_t l = strlen(s);
  memcpy(b + n, s, l);
  n += l;
  do { b[n++] = 0; } while (n % 4);
  return n;
}

// tag: 0 = no args, 'i' = int, 's' = string
static void oscSend(const char* path, char tag, int32_t iv = 0, const char* sv = nullptr, float fv = 0) {
  if (!netUp) return;
  char addr[96];
  snprintf(addr, sizeof(addr), "%s/%s", CHOPPA, path);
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
  IPAddress to = choppaKnown ? choppaIP : WiFi.broadcastIP();
  osc.beginPacket(to, CHOPPA_PORT);
  osc.write(b, n);
  osc.endPacket();
  Serial.printf("osc %s %s%s\n", to.toString().c_str(), addr, choppaKnown ? "" : " (broadcast)");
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
    }
  }
  // Not joined after 12 s: say why once — the S3 is 2.4 GHz only, and an
  // iPhone hotspot without Maximize Compatibility is 5 GHz.
  static bool diagnosed = false;
  if (!up && !diagnosed && millis() > 12000) {
    diagnosed = true;
#ifdef WIFI_SSID
    WiFi.disconnect();
    delay(100);
    int n = WiFi.scanNetworks();
    bool seen = false;
    for (int i = 0; i < n; i++) {
      if (WiFi.SSID(i) == WIFI_SSID) {
        seen = true;
        Serial.printf("wifi: %s seen ch %d rssi %d, status %d — check the password\n",
                      WIFI_SSID, WiFi.channel(i), WiFi.RSSI(i), WiFi.status());
      }
    }
    if (!seen) {
      Serial.printf("wifi: %s not seen in %d 2.4 GHz networks — hotspot on 5 GHz? turn on Maximize Compatibility\n", WIFI_SSID, n);
      for (int i = 0; i < n; i++) Serial.printf("  seen: %s ch %d rssi %d\n", WiFi.SSID(i).c_str(), WiFi.channel(i), WiFi.RSSI(i));
    }
    WiFi.scanDelete();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
#endif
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
    char buf[48] = {0};
    osc.read((uint8_t*)buf, sizeof(buf) - 1);
    osc.flush();
    if (from != WiFi.localIP()) {
      choppaFound(from, "reply");
      Serial.printf("choppa says %s\n", buf);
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

// Keymap: two layers of one action per HID usage (modifiers are usages
// 0xE0-0xE7). Layer 1 is live while an ACT_LAYER key is held (space = fx mode).
// The brototype choppa page replaces it over serial; it persists in NVS.
//   page → S3: 0xA6, count, count × [usage, action | 0x80 for layer 1, arg], sum8
//              0xA7 → S3 prints "keymap <hex usage,action,arg ...>"
// Addresses are Choppa iOS's own (spec §2.15, Choppa 1.13.3 build 264).
enum : uint8_t { ACT_NONE, ACT_PAD, ACT_BANK, ACT_PLAY, ACT_STOP, ACT_ARM, ACT_MODE,
                 ACT_HOLD, ACT_FX, ACT_LAYER, ACT_FXLVL, ACT_COUNT };
enum : uint8_t { FX_PING = 1, FX_REV = 2, FX_DOWN12 = 3, FX_UP12 = 4, FX_PUNCH = 5, FX_COUNT };
static const char* FX_NAMES[4] = {"delay", "reverb", "crush", "filter"};
struct KeyAct { uint8_t act; uint8_t arg; };
static KeyAct keymap[2][256];
static KeyAct downAct[256];  // what each held key did when it went down
static Preferences prefs;

static void keymapDefault() {
  memset(keymap, 0, sizeof(keymap));
  // pads 1-12: W E R T / S D F G / X C V B
  static const uint8_t PADS[12] = {0x1a, 0x08, 0x15, 0x17, 0x16, 0x07, 0x09, 0x0a, 0x1b, 0x06, 0x19, 0x05};
  for (int i = 0; i < 12; i++) keymap[0][PADS[i]] = {ACT_PAD, (uint8_t)(i + 1)};
  // bank chords: esc q caps a → banks 1-4
  static const uint8_t HOLDS[4] = {0x29, 0x14, 0x39, 0x04};
  for (int i = 0; i < 4; i++) keymap[0][HOLDS[i]] = {ACT_HOLD, (uint8_t)i};
  keymap[0][0xe1] = keymap[0][0xe5] = {ACT_FX, FX_PING};    // shift
  keymap[0][0x1d] = {ACT_FX, FX_REV};                        // z
  keymap[0][0xe0] = keymap[0][0xe4] = {ACT_FX, FX_DOWN12};  // ctrl
  keymap[0][0xe2] = keymap[0][0xe6] = {ACT_FX, FX_PUNCH};   // alt = record over the pad
  keymap[0][0x2c] = {ACT_LAYER, 1};                          // space = fx mode
  // fx mode: columns are effects, rows intensity 1-3
  static const uint8_t COLS[4][3] = {{0x1a, 0x16, 0x1b}, {0x08, 0x07, 0x06}, {0x15, 0x09, 0x19}, {0x17, 0x0a, 0x05}};
  for (int fx = 0; fx < 4; fx++)
    for (int lvl = 0; lvl < 3; lvl++) keymap[1][COLS[fx][lvl]] = {ACT_FXLVL, (uint8_t)(fx << 2 | (lvl + 1))};
}

static void keymapLoad() {
  prefs.begin("chorder", false);
  if (prefs.getBytesLength("map2") == sizeof(keymap)) {
    prefs.getBytes("map2", keymap, sizeof(keymap));
    Serial.println("keymap loaded from flash");
    return;
  }
  keymapDefault();
  Serial.println("keymap default");
}

static void keymapDump() {
  Serial.print("keymap");
  for (int l = 0; l < 2; l++)
    for (int u = 0; u < 256; u++) {
      if (keymap[l][u].act == ACT_NONE) continue;
      Serial.printf(" %02x%02x%02x", u, keymap[l][u].act | (l ? 0x80 : 0), keymap[l][u].arg);
    }
  Serial.println();
}

// Serial command parser, polled from the USB client task.
static void serialPoll() {
  static uint8_t buf[2 + 3 * 255 + 1];
  static int have = 0;
  static int need = 0;
  while (Serial.available()) {
    uint8_t b = Serial.read();
    if (have == 0) {
      if (b == 0xA7) { keymapDump(); continue; }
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
    memset(keymap, 0, sizeof(keymap));
    for (int i = 0; i < count; i++) {
      const uint8_t* e = buf + 2 + 3 * i;
      uint8_t act = e[1] & 0x7f;
      if (act < ACT_COUNT) keymap[e[1] >> 7][e[0]] = {act, e[2]};
    }
    prefs.putBytes("map2", keymap, sizeof(keymap));
    Serial.printf("keymap saved %d keys\n", count);
    have = 0;
  }
}

// /pad/{n}/play [f semitones, f velocity] — n is 0-based on iOS.
static void padPlay(int pad1, float semi) {
  if (!netUp) return;
  char addr[64];
  snprintf(addr, sizeof(addr), "%s/pad/%d/play", CHOPPA, pad1 - 1);
  uint8_t b[96];
  size_t n = oscPad(b, 0, addr);
  n = oscPad(b, n, ",ff");
  const float args[2] = {semi, 1.0f};
  for (float f : args) {
    uint32_t bits;
    memcpy(&bits, &f, 4);
    b[n++] = bits >> 24; b[n++] = bits >> 16; b[n++] = bits >> 8; b[n++] = bits;
  }
  IPAddress to = choppaKnown ? choppaIP : WiFi.broadcastIP();
  osc.beginPacket(to, CHOPPA_PORT);
  osc.write(b, n);
  osc.endPacket();
  Serial.printf("osc %s %s %+.0f%s\n", to.toString().c_str(), addr, semi, choppaKnown ? "" : " (broadcast)");
}

// Bank chords (ACT_HOLD): hold the key and every pad plays from that bank;
// let go and Choppa goes back to the bank it was on. Tapped alone it
// switches bank for good.
// Pad fx (ACT_FX) held like shift: ping / rev ride Choppa's own momentary
// /hold/ping and /hold/rev; ±12 goes on the pad's /play.
// Fx mode (ACT_LAYER): while held, keys use layer 1 — ACT_FXLVL sets an
// effect to 1/3, 2/3 or full; the same level again turns it off.
static int curBank = 0;
static int bankBeforeHold = -1;
static uint8_t holdKeys[6];
static int holdN = 0;
static uint8_t tapKey = 0;
static uint8_t fxHeld[FX_COUNT];
static uint8_t layerHeld = 0;
static uint8_t fxLevel[4];

static void setBank(int b) {
  if (b == curBank) return;
  oscSend("bank", 'i', b);
  curBank = b;
}

static void choppaKey(uint8_t u) {
  static const char* MODES[3] = {"perf", "seq", "cfg"};
  KeyAct k = keymap[0][u];
  if (layerHeld && keymap[1][u].act != ACT_NONE) k = keymap[1][u];
  downAct[u] = k;
  if (k.act != ACT_HOLD) tapKey = 0;
  char path[48];
  switch (k.act) {
    case ACT_PAD: {
      if (holdN > 0) {
        if (bankBeforeHold < 0) bankBeforeHold = curBank;
        setBank(keymap[0][holdKeys[holdN - 1]].arg & 3);
      }
      if (fxHeld[FX_PUNCH]) {
        // /rec/punch records over chop n only and needs ARM; it runs the
        // chop's length (or until stopped, with FLEX PUNCH on).
        oscSend("rec/arm", 'i', 1);
        oscSend("rec/punch", 'i', k.arg - 1);
        return;
      }
      float semi = (fxHeld[FX_UP12] ? 12.f : 0.f) - (fxHeld[FX_DOWN12] ? 12.f : 0.f);
      padPlay(k.arg, semi);
      return;
    }
    case ACT_HOLD:
      if (holdN < 6) holdKeys[holdN++] = u;
      tapKey = u;
      return;
    case ACT_FX:
      if (k.arg >= FX_COUNT) return;
      if (fxHeld[k.arg]++ == 0) {
        if (k.arg == FX_PING) oscSend("hold/ping", 'i', 1);
        if (k.arg == FX_REV) oscSend("hold/rev", 'i', 1);
      }
      return;
    case ACT_LAYER:
      layerHeld++;
      return;
    case ACT_FXLVL: {
      uint8_t fx = (k.arg >> 2) & 3, lvl = k.arg & 3;
      fxLevel[fx] = fxLevel[fx] == lvl ? 0 : lvl;
      snprintf(path, sizeof(path), "fx/%s", FX_NAMES[fx]);
      oscSend(path, 'f', 0, nullptr, fxLevel[fx] / 3.0f);
      return;
    }
    case ACT_BANK:
      oscSend("bank", 'i', k.arg & 3);
      curBank = k.arg & 3;
      bankBeforeHold = -1;
      return;
    case ACT_PLAY: oscSend("transport/play", 'i', 1); return;
    case ACT_STOP: oscSend("pad/stop-all", 0); return;
    case ACT_ARM: oscSend("rec/arm", 0); return;
    case ACT_MODE: snprintf(path, sizeof(path), "mode/%s", MODES[k.arg % 3]); oscSend(path, 0); return;
    default: return;
  }
}

static void choppaKeyUp(uint8_t u) {
  const KeyAct k = downAct[u];
  downAct[u] = {ACT_NONE, 0};
  if (k.act == ACT_FX) {
    if (k.arg < FX_COUNT && fxHeld[k.arg] && --fxHeld[k.arg] == 0) {
      if (k.arg == FX_PING) oscSend("hold/ping", 'i', 0);
      if (k.arg == FX_REV) oscSend("hold/rev", 'i', 0);
    }
    return;
  }
  if (k.act == ACT_LAYER) {
    if (layerHeld) layerHeld--;
    return;
  }
  if (k.act != ACT_HOLD) return;
  for (int i = 0; i < holdN; i++) {
    if (holdKeys[i] != u) continue;
    memmove(holdKeys + i, holdKeys + i + 1, holdN - i - 1);
    holdN--;
    break;
  }
  if (tapKey == u) {
    tapKey = 0;
    setBank(k.arg & 3);
    bankBeforeHold = -1;
    return;
  }
  if (holdN > 0) return;
  if (bankBeforeHold >= 0) setBank(bankBeforeHold);
  bankBeforeHold = -1;
}

static void choppaReport(const uint8_t* prev, const uint8_t* r) {
  for (int bit = 0; bit < 8; bit++) {  // modifiers are usages 0xE0-0xE7
    bool was = prev[0] & (1 << bit), now = r[0] & (1 << bit);
    if (was && !now) choppaKeyUp(0xE0 + bit);
  }
  for (int i = 2; i < 8; i++) {
    if (prev[i] > 3 && !inReport(r, prev[i])) choppaKeyUp(prev[i]);
  }
  for (int bit = 0; bit < 8; bit++) {  // modifiers down before keys
    bool was = prev[0] & (1 << bit), now = r[0] & (1 << bit);
    if (!was && now) choppaKey(0xE0 + bit);
  }
  for (int i = 2; i < 8; i++) {
    if (r[i] > 3 && !inReport(prev, r[i])) choppaKey(r[i]);
  }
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
        choppaReport(k->prev, r);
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

static void attachInterface(usb_device_handle_t dev, uint8_t addr, uint8_t iface, uint8_t alt, uint8_t ep, uint16_t mps) {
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
  usb_host_transfer_alloc(64, 0, &k->ctrl);
  usb_host_transfer_alloc(mps < 8 ? 8 : mps, 0, &k->in);
  k->ctrl->device_handle = dev;
  k->ctrl->bEndpointAddress = 0;
  k->ctrl->callback = ctrlCb;
  k->ctrl->context = k;
  submitHidRequest(k, 0x0B, 0);  // SET_PROTOCOL boot
}

static void openDevice(uint8_t addr) {
  usb_device_handle_t dev;
  if (usb_host_device_open(client, addr, &dev) != ESP_OK) return;

  const usb_device_desc_t* dd;
  usb_host_get_device_descriptor(dev, &dd);
  Serial.printf("dev %u: %04X:%04X class %u\n", addr, dd->idVendor, dd->idProduct, dd->bDeviceClass);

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
    attachInterface(dev, addr, iface, alt, e->bEndpointAddress, e->wMaxPacketSize & 0x7FF);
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
  keymapLoad();

#ifdef WIFI_SSID
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("wifi joining %s\n", WIFI_SSID);
#ifdef CHOPPA_HOST
  choppaIP.fromString(CHOPPA_HOST);
  choppaKnown = true;
#endif
#else
  Serial.println("wifi off: no secrets.h (copy secrets.h.example)");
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
