// Keymap and profile types for chorder_host. A header so Arduino's generated
// prototypes can see them.
#pragma once
#include <stdint.h>

enum : uint8_t { ACT_NONE, ACT_PAD, ACT_BANK, ACT_PLAY, ACT_STOP, ACT_ARM, ACT_MODE,
                 ACT_HOLD, ACT_FX, ACT_LAYER, ACT_FXLVL, ACT_SEND, ACT_COUNT };
enum : uint8_t { FX_PING = 1, FX_REV = 2, FX_DOWN12 = 3, FX_UP12 = 4, FX_PUNCH = 5, FX_COUNT };
struct KeyAct { uint8_t act; uint8_t arg; };

// A profile's own OSC addresses, fired by ACT_SEND (arg = slot):
//   "<path> [hold | i <n> | f <x> | s <text>]" — path is under the target's prefix
//   unless it starts with '/'; hold sends i 1 on press and i 0 on release.
static const int MAX_SENDS = 16;
static const int SEND_LEN = 40;

struct Target {
  uint8_t ip[4];  // 0.0.0.0 = auto: the discovered Choppa, else broadcast
  uint16_t port;
  char prefix[40];
};
struct ProfHead {
  uint16_t vid, pid;
  char name[32];
  Target tgt;
};
struct Prof {
  bool used;
  uint32_t id;  // 0 = default profile
  uint8_t refs;  // attached keyboard interfaces using it
  ProfHead h;
  KeyAct map[2][256];
  char sends[MAX_SENDS][SEND_LEN];
  KeyAct downAct[256];  // what each held key did when it went down
  // play state: bank chords, held fx, fx mode, effect levels
  int curBank;
  int bankBeforeHold;
  uint8_t holdKeys[6];
  int holdN;
  uint8_t tapKey;
  uint8_t fxHeld[FX_COUNT];
  uint8_t layerHeld;
  uint8_t fxLevel[4];
  uint8_t armHeld;  // ACT_ARM keys down: a pad pressed meanwhile records while held
  bool armUsed;     // a pad recorded during this ARM hold (so its release is not a tap)
  uint8_t recKey;   // the pad key recording right now, 0 = none
  uint8_t recPad;   // its chop, 0-based
};
