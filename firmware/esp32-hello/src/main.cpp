#include <Arduino.h>

#ifndef RGB_PIN
#define RGB_PIN 48
#endif

const uint8_t BRIGHT = 40;  // WS2812 is blinding at 255
const uint8_t colors[3][3] = {{BRIGHT, 0, 0}, {0, BRIGHT, 0}, {0, 0, BRIGHT}};
const char *names[3] = {"red", "green", "blue"};

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.printf("\nESP32-S3 up. RGB pin = GPIO%d, flash = %u MB, PSRAM = %u KB\n",
                RGB_PIN, ESP.getFlashChipSize() / (1024 * 1024), ESP.getPsramSize() / 1024);
}

void loop() {
  static uint8_t i = 0;
  neopixelWrite(RGB_PIN, colors[i][0], colors[i][1], colors[i][2]);
  Serial.printf("hello from ESP32-S3  (LED: %s)\n", names[i]);
  i = (i + 1) % 3;
  delay(1000);
}
