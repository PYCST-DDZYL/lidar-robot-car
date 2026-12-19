// Motor test: L298N driven by ESP32-S3, ENA/ENB jumpers left on.
// Motor A = IN1/IN2 (GPIO1/2), Motor B = IN3/IN4 (GPIO42/41).
// RGB LED shows which step is running. Lift the wheels off the table first.
#include <Arduino.h>

const int IN1 = 1, IN2 = 2, IN3 = 42, IN4 = 41;
const int SPEED = 150;  // 0-255, ~60% so the TT motors get ~4V average

void led(int r, int g, int b) { neopixelWrite(RGB_PIN, r, g, b); }

void stopAll() {
  analogWrite(IN1, 0); analogWrite(IN2, 0);
  analogWrite(IN3, 0); analogWrite(IN4, 0);
}

void motorA(int s) { analogWrite(IN1, s > 0 ? s : 0); analogWrite(IN2, s < 0 ? -s : 0); }
void motorB(int s) { analogWrite(IN3, s > 0 ? s : 0); analogWrite(IN4, s < 0 ? -s : 0); }

void step(const char *name, int a, int b, int r, int g, int bl) {
  Serial.println(name);
  led(r, g, bl);
  motorA(a); motorB(b);
  delay(2000);
  stopAll(); led(0, 0, 0);
  delay(1000);
}

void setup() {
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopAll();
  Serial.begin(115200);
  delay(3000);
}

void loop() {
  step("RED:    motor A forward",  SPEED, 0,      40, 0, 0);
  step("YELLOW: motor A backward", -SPEED, 0,     40, 40, 0);
  step("BLUE:   motor B forward",  0, SPEED,      0, 0, 40);
  step("PURPLE: motor B backward", 0, -SPEED,     40, 0, 40);
  step("GREEN:  both forward",     SPEED, SPEED,  0, 40, 0);
  Serial.println("--- pause, repeating ---");
  delay(3000);
}
