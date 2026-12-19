#!/usr/bin/env bash
# Build and flash over WiFi: ./ota.sh [car address]   (default lidarcar.local)
# Needs OTA_PASS in include/secrets.h and the firmware already running on the car.
set -e
cd "$(dirname "$0")"
HOST="${1:-lidarcar.local}"
PASS=$(sed -n 's/^#define OTA_PASS "\(.*\)"$/\1/p' include/secrets.h)
[ -n "$PASS" ] || { echo "no OTA_PASS in include/secrets.h"; exit 1; }
pio run
curl -sS -m 150 -u "car:$PASS" -H "Origin: http://$HOST" \
  -F "image=@.pio/build/esp32-s3-devkitc-1/firmware.bin" "http://$HOST/update" | sed 's/<[^>]*>//g'
echo
