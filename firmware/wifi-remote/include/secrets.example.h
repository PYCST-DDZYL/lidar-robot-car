// Copy this file to secrets.h (same folder) and fill in your home WiFi.
// secrets.h is in .gitignore so the password never goes to GitHub.
// ESP32 only joins 2.4 GHz networks.
#pragma once
#define WIFI_SSID "your-wifi-name"
#define WIFI_PASS "your-wifi-password"

// Password for wireless firmware updates at http://lidarcar.local/update (user "car").
// Leave it out to switch wireless updates off.
#define OTA_PASS "pick-a-long-random-password"
