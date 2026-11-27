#!/usr/bin/env bash
# Build the public chorder_host firmware for flashing from the browser
# (brototype chorder page → firmware). Writes brototype/firmware/.
#
# Built from a copy of the sketch without secrets.h, so no WiFi names or
# passwords end up in the published image; WiFi is set from the page instead.
set -euo pipefail
cd "$(dirname "$0")"

FQBN="esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=default,FlashSize=8M,PSRAM=opi"
OUT="${OUT:-../brototype/firmware}"  # OUT=dir ./build_web.sh to write elsewhere
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT

mkdir -p "$TMP/chorder_host" "$TMP/out" "$OUT"
cp chorder_host.ino chorder_types.h "$TMP/chorder_host/"
arduino-cli compile --fqbn "$FQBN" --output-dir "$TMP/out" "$TMP/chorder_host"
CORE=$(arduino-cli compile --fqbn "$FQBN" --show-properties "$TMP/chorder_host" | sed -n 's/^runtime.platform.path=//p')

cp "$TMP/out/chorder_host.ino.bootloader.bin" "$OUT/bootloader.bin"
cp "$TMP/out/chorder_host.ino.partitions.bin" "$OUT/partitions.bin"
cp "$CORE/tools/partitions/boot_app0.bin" "$OUT/boot_app0.bin"
cp "$TMP/out/chorder_host.ino.bin" "$OUT/chorder_host.bin"

VERSION=$(git rev-parse --short HEAD)
git diff --quiet HEAD -- chorder_host.ino chorder_types.h || VERSION="$VERSION+"

python3 - "$OUT" "$VERSION" <<'PY'
import hashlib, json, os, re, sys, time
out, version = sys.argv[1], sys.argv[2]
parts = [('bootloader.bin', 0x0), ('partitions.bin', 0x8000), ('boot_app0.bin', 0xe000), ('chorder_host.bin', 0x10000)]
# Refuse to publish if any value from secrets.h made it into an image.
if os.path.exists('secrets.h'):
    vals = [v.encode() for v in re.findall(r'#define\s+\w+\s+"([^"]*)"', open('secrets.h').read()) if len(v) >= 4]
    for name, _ in parts:
        data = open(os.path.join(out, name), 'rb').read()
        if any(v in data for v in vals):
            for n, _ in parts:
                os.remove(os.path.join(out, n))
            sys.exit(f'{name} contains a value from secrets.h; nothing published')
manifest = {
    'name': 'chorder_host',
    'chip': 'ESP32-S3',
    'version': version,
    'built': time.strftime('%Y-%m-%d %H:%M %Z'),
    'parts': [{'path': n, 'offset': o, 'size': os.path.getsize(os.path.join(out, n)),
               'sha256': hashlib.sha256(open(os.path.join(out, n), 'rb').read()).hexdigest()} for n, o in parts],
}
json.dump(manifest, open(os.path.join(out, 'manifest.json'), 'w'), indent=1)
print(f"brototype/firmware: chorder_host {version}, {manifest['parts'][3]['size']} bytes app")
PY
