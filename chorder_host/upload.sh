#!/usr/bin/env bash
# Compile and upload chorder_host (S3 #A, USB host side) over the CH343 UART port.
set -euo pipefail
cd "$(dirname "$0")"

FQBN="esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=default,FlashSize=8M,PSRAM=opi"

if [[ "${1:-}" == "--port" && -n "${2:-}" ]]; then
  PORT="$2"
elif [[ "${1:-}" == /dev/* ]]; then
  PORT="$1"
else
  PORT=$(arduino-cli board list | awk '/usbmodem|usbserial|wchusbserial/ && /USB/ {print $1; exit}')
fi

if [[ -z "$PORT" ]]; then
  echo "No S3 serial port found." >&2
  echo "Usage: $0 [--port /dev/cu.usbmodemXXX]" >&2
  exit 1
fi

arduino-cli compile --fqbn "$FQBN" .
arduino-cli upload -p "$PORT" --fqbn "$FQBN" .
echo "Monitor: arduino-cli monitor -p $PORT -c baudrate=115200"
