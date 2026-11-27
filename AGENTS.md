# Setting up a keyboard on a chorder (for AI agents)

A person plugs a USB keyboard into their chorder S3 and says something like *"I just plugged in a K585W-RGB, give me the basic layout so I can start mapping it."* Your job is to put a drawing of that keyboard on the S3, so the [chorder page](https://brototype.lucianlabs.ca/chorder.html) shows it and they can start mapping keys.

Everything lives on the S3, per keyboard: its profile (name, keymap, OSC target, send slots) and its drawing (the layout). **Never edit or flash firmware for this.** A new keyboard needs only serial commands or a pasted JSON.

## Three ways to deliver it

**Add it to the layout registry** (no access to their computer needed): put the layout JSON in [layouts/](layouts/) with a `"name"` and a `"rev"` (raise it on every change), and map the keyboard's USB VID:PID to the file in [layouts/index.json](layouts/index.json) (uppercase hex, as the chorder page shows it next to the keyboard). The chorder page fetches the registry and writes the drawing to the S3 itself, through the cable it already holds: when the S3 has no drawing for that keyboard, or the file's rev is newer than the one applied in that browser. A drawing the person edited on the page is never replaced. GitHub serves the files with a 5-minute cache.


**You can run commands on their computer** (Claude Code, a terminal agent):

```bash
python3 chorder_host/chorder.py list                 # find the keyboard: the "prof" line ending in its name, attached = 1
python3 chorder_host/chorder.py select <id>          # edit that keyboard's profile
python3 chorder_host/chorder.py cmd "name K585W-RGB" # optional: name it
python3 chorder_host/chorder.py layout set k585.json # store the drawing (format below)
python3 chorder_host/chorder.py layout get           # check what is stored
```

`chorder.py` needs `pip install pyserial`. Only one program can hold the serial port, so ask the person to click **disconnect S3** on the page first (and stop `relay.py` if it runs). Afterwards they reconnect and see the drawing.

**You are a chat assistant without a terminal:** reply with the layout JSON in a code block. The person opens the chorder page, connects the S3, expands **layout JSON · set up a new keyboard with your AI**, pastes it and clicks **write to the S3**.

## Layout JSON

```json
{
 "rotate": 0,
 "keys": [
  {"key": "ESC", "x": 1.3, "y": 0},
  {"key": "TAB", "x": 1.3, "y": 1, "w": 1.5},
  {"key": "SPACE", "x": 5.2, "y": 4, "w": 2.6},
  {"key": null, "x": 0, "y": 0, "label": "M1"}
 ]
}
```

- `x`, `y`, `w`, `h` are in key units (1 = one normal key), from the top-left corner, in steps of 0.1. `w` and `h` default to 1. Use real widths for wide keys (Tab 1.5, Caps 1.8, Shift 2.3, Space as wide as it is). Staggered columns (split keyboards) are fine: give each key its own `y`.
- `key` is the HID key the keyboard sends in its default (boot) mode, by name:
  `A`–`Z`, `0`–`9`, `F1`–`F24`, `ENTER ESC BSPC TAB SPACE MINUS EQUAL LBRC RBRC BSLS SCLN QUOT GRV COMM DOT SLSH CAPS`, `INS HOME PGUP DEL END PGDN RIGHT LEFT DOWN UP`, and the modifiers `LCTL LSFT LALT LGUI RCTL RSFT RALT RGUI`. Anything else: `"0x68"` (the usage number in hex).
- `"key": null` with a `label` (6 characters at most) draws a key whose code you don't know: macro keys, layer keys, knobs. The person presses it, it shows up under the keyboard as "not on this layout", and they drag it onto that spot.
- `rotate` turns the drawing counter-clockwise by 0, 90, 180 or 270 degrees, for a keyboard that sits sideways on the desk (a Corne half turned 90).
- 128 keys at most. Unknown key names are rejected with a message naming the key.

Draw what you know about the model (rows, key widths, where the macro keys sit) and say which parts you are unsure of. The person fixes the rest by pressing keys and dragging on the page. A rough drawing they can fix in a minute beats no drawing.

## After the drawing

Tell the person to open the chorder page, connect the S3 and:

- press keys: each lights up on the drawing; keys that aren't drawn appear below it, ready to drag into place
- click a key to set what it does (pad, bank, play, arm, fx, a send slot, …), saved to the S3 at once
- hold ⌘ and press 1–4 on that keyboard for up to 4 pages (profiles) on the same keyboard, each with its own target and keymap; all pages share the drawing

To find out which codes keys send, run `python3 chorder_host/chorder.py keys 30` and ask the person to press them.

## Serial reference

Commands are `0xA8 <text>\n` at 115200 baud on the S3's CH343 (serial) port. The full list is in [README.md](README.md#serial-protocol-115200); the layout ones:

```
layout begin [<rotation 0|90|180|270>]
layout key <x> <y> <w> <h> <usage hex | -> [label]
layout end                (stores it for the edited profile's keyboard)
layout clear
layout                    → layout <keyboard id> <rotation> <n>, n × "lk x y w h usage|- label", layout end
```

Examples: [layouts/](layouts/). Add one when you have drawn a keyboard well.
