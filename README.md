# chorder

Any USB keyboard in, OSC out. An ESP32-S3 reads a plugged-in keyboard as a USB host and turns keys and chords into OSC, over WiFi or down the USB cable to the computer. Each keyboard you plug in gets its own profile, so swapping keyboards swaps the mapping and where it sends.

**Web panel: [brototype.lucianlabs.ca](https://brototype.lucianlabs.ca)** (Chrome / Edge, WebSerial). Connect the S3 to:

- [chorder](https://brototype.lucianlabs.ca/chorder.html): the keyboards stored on the S3 and their pages, each page's target and OSC sends, a live keyboard preview, WiFi setup, and **flashing the firmware from the browser**
- [choppa keys](https://brototype.lucianlabs.ca/choppa.html): map keys to [WaveLoop Choppa](https://brototype.lucianlabs.ca/choppa.html) pads, bank chords, fx and send slots, then write the keymap to the S3

## Quick start, no toolchain

1. Plug the S3's serial (CH343) port into the computer and a keyboard into its OTG port.
2. Open the [chorder page](https://brototype.lucianlabs.ca/chorder.html), click **flash chorder firmware** and pick the S3's port.
3. Connect, add your WiFi network in the WiFi panel (2.4 GHz only), and map keys.
4. New keyboard? Tell your AI what you plugged in and point it at [AGENTS.md](AGENTS.md): it draws the keyboard onto the S3 (through the cable, or as JSON you paste into the page), no firmware change needed.

## Hardware

- ESP32-S3 N8R8 board with two USB-C ports (YD-ESP32-S3 style)
- The **serial (CH343) port** goes to the computer: flashing, log, web panel, wired OSC
- The **OTG port** takes the keyboard. Its VBUS only powers the keyboard if the "USB-OTG" pads are bridged or 5V is fed

## How it works

- **Profiles.** Every keyboard is identified by its VID, PID and serial number. The first time one is plugged in it gets a blank profile, saved in NVS: a keymap (two layers, empty), an OSC target (host, port, address prefix, copied from the default), a name and 16 send slots. Set it up from the chorder page.
- **Pages.** Hold ⌘ (GUI) and press 1–4 on the keyboard to switch between up to 4 profiles for the same keyboard, e.g. one per app. The S3 remembers the last page.
- **Sends.** A key can fire one of its profile's send slots: `path` (trigger), `path hold` (1 on press, 0 on release), `path i 3`, `path f 0.5`, `path s text`. Paths are under the target's prefix unless they start with `/`.
- **Targets.** `auto` sends to the Choppa it discovers on the LAN (else broadcast), an IP sends there, and `usb` sends down the serial cable as SLIP frames; `chorder_host/relay.py` on the computer forwards them to `127.0.0.1:<port>` for apps that only listen locally.
- **Drawings.** Each keyboard's layout for the page (key positions, widths, rotation) is stored on the S3 too, written by the page (drag keys, paste layout JSON) or by an agent with `chorder_host/chorder.py`. See [AGENTS.md](AGENTS.md) and [layouts/](layouts/).
- **Momentary record.** Hold a key set to ARM (or PUNCH) and press a pad: that chop records while the pad is held (`/pad/{n}/rec 1`, then `0`; Choppa 1.13.4+).
- **WiFi.** Up to 3 networks set from the web panel are stored on the S3 and tried in order, then any compiled in from `secrets.h`. Passwords are never printed back.

## Build it yourself

```bash
cp chorder_host/secrets.h.example chorder_host/secrets.h   # optional built-in WiFi, gitignored
./chorder_host/upload.sh                                    # arduino-cli + esp32 core 3.3.x
```

FQBN: `esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=default,FlashSize=8M,PSRAM=opi` (default 8 MB partitions).

Your own build can also go on from the browser: the chorder page's **your own build** takes the app `.bin` (`arduino-cli compile --output-dir out` → `chorder_host.ino.bin`) and writes it at 0x10000, keeping the stored profiles and WiFi. That makes it a workable loop for coding your own S3 behaviour with an agent: edit the sketch, compile, flash from the page, watch the log.

`chorder_host/build_web.sh` builds the image the page publishes (`OUT=firmware ./chorder_host/build_web.sh`). It builds from a copy without `secrets.h` and refuses to publish if any `secrets.h` value ends up in an image.

## Serial protocol (115200)

- Key frames: `0xA5, len, addr, iface, 8-byte boot report` (also on UART1, GPIO17/18 at 921600)
- Keymap write to the edited profile: `0xA6, count, count × [usage, action | 0x80 for the fx layer, arg], sum8`
- Dump the edited profile: `0xA7` → `profile <id> <vid:pid> <ip|auto|usb> <port> <prefix> <name>`, `send N <spec>` lines, `keymap <hex usage·action·arg ...>`
- Commands: `0xA8 <text>\n`
  - `list`, `select <id|default>`, `name <text>`, `target <ip|auto|usb> <port> <prefix>`, `forget <id>`
  - `send <slot> [<spec>]`, `fire <slot>`, `page <1-4>`
  - `wifi`, `wifi set <1-3> <ssid><TAB><password>`, `wifi forget <1-3>`, `wifi join`
  - `layout`, `layout begin [<rotation>]`, `layout key <x> <y> <w> <h> <usage hex|-> [label]`, `layout end`, `layout clear` (see AGENTS.md)
  - `key <usage hex> <1|0>`: press or release a key on the edited profile, for testing
- Wired OSC: `0xC0, SLIP-escaped [port hi, port lo, OSC packet], 0xC0`
- Choppa: UDP 9108, replies on 9109, discovery via announce on 9099
