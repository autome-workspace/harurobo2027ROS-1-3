// Main controller example, separate from the Dual-CAN bridge firmware.
// Requires MAS_CAN_Library v1.0.0. These pins are for the ESP32 MAS controller.
#include <Arduino.h>
#include <mas/can.h>
mas::can::Host can;
auto motor = can.md(0);
bool run = false;
uint32_t startedAt = 0;
void setup() {
    Serial.begin(115200);
    can.begin(5, 4);
    can.waitReady(1500);
    Serial.println("g: run 3 seconds, s: stop, e: E-stop, c: clear (then g)");
}
void loop() {
    can.update();
    while (Serial.available()) {
        const char c = Serial.read();
        if (c == 'g' && motor.ready() && motor.online() && !can.estopped() && !motor.estopLatched()) {
            run = true;
            startedAt = millis();
        }
        if (c == 's') run = false;
        if (c == 'e') { run = false; can.estop(); }
        if (c == 'c') { run = false; can.clearEstop(); }
    }
    if (millis() - startedAt >= 3000 || can.estopped() || motor.estopLatched()) run = false;
    // Host API uses rad/s at the output shaft: 1.0472 rad/s = 10 rpm.
    motor.setSpeed(run ? 1.0471976f : 0.0f);
}
