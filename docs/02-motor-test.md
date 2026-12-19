# 02 · Motor test

`firmware/motor-test` spins each wheel forward/back at ~60% PWM (ENA/ENB jumpers on). All 4 steps work.

| Wiring | |
|---|---|
| GPIO1 → IN1, GPIO2 → IN2 | Motor A = **right** wheel (front = caster end) |
| GPIO42 → IN3, GPIO41 → IN4 | Motor B = **left** wheel |
| ESP32 GND → L298N GND (with battery −) | common ground |

**Direction note:** the code's "forward" drives the car toward the caster end. That end is the front since 2026-12-19 (it drove better), so `drive()` passes the signs straight through; before, the curved end was the front and both motors were inverted. Seen from the caster-end front, motor A (GPIO1/2) is the **right** wheel, so `drive()` sends the left command to motor B. No rewiring needed.

Gotcha: the battery's red wire slipped out of the +12V terminal while wiring. Tug-test every screw terminal.
