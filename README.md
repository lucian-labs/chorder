# chorder

Any USB keyboard in, anything out. An ESP32-S3 reads a plugged-in keyboard as a USB host and turns key chords into OSC over WiFi (today: driving [WaveLoop Choppa](https://brototype.lucianlabs.ca/choppa.html) pads, banks and momentary effects), with MIDI / HID out on the roadmap.

**Web panel: [brototype.lucianlabs.ca](https://brototype.lucianlabs.ca)**. Connect the S3 over WebSerial (Chrome / Edge) to watch the keyboard live, remap keys and write the keymap to the board:

- [choppa keys](https://brototype.lucianlabs.ca/choppa.html): map keys to Choppa pads, bank chords, fx and fx-mode levels
- [chorder](https://brototype.lucianlabs.ca/chorder.html): chord engine preview with HID / MIDI / OSC outputs, usable with just the Mac keyboard

## Hardware

- ESP32-S3 N8R8 board with two USB-C ports (YD-ESP32-S3 style)
- The **serial (CH343) port** goes to the computer (flashing, log, web panel)
- The **OTG port** takes the keyboard. Its VBUS only powers the keyboard if the "USB-OTG" pads are bridged or 5V is fed

## Build

```bash
cp chorder_host/secrets.h.example chorder_host/secrets.h   # WiFi creds, gitignored
./chorder_host/upload.sh                                    # needs arduino-cli + esp32 core 3.3.x
```

FQBN: `esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=default,FlashSize=8M,PSRAM=opi`.
WiFi is 2.4 GHz only. On an iPhone hotspot, turn on Maximize Compatibility.

## Protocol

- Key frames on serial (115200, mirrored to UART1 at 921600 on GPIO17/18): `0xA5, len, addr, iface, 8-byte boot report`
- Keymap write: `0xA6, count, count × [usage, action | 0x80 for fx layer, arg], sum8`. It persists in NVS
- Keymap read: `0xA7` → `keymap <hex usage·action·arg ...>`
- Choppa OSC: UDP 9108, replies on 9109, discovery via announce on 9099
