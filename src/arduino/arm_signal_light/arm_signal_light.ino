#include "ArmSignalLight.h"

// Dedicated USB light bench sketch; this does not receive ER12 radio data.
// Haikui 4-channel MOS board: select the 3.3V signal SKU and H jumpers.
// After completing docs/ARM_SIGNAL_LIGHT.md wiring checks, change Reserved
// below to ActiveHigh3V3. GPIO25/32/33 then drive IN1/2/3; boot/timeout is red.
// Channel 4 and the white buzzer lead are unused. No 24 V goes to the ESP32.
constexpr auto outputMode = ArmSignalLight::OutputMode::Reserved;
ArmSignalLight signalLight(Serial, outputMode);

void setup() {
    Serial.begin(115200);
    signalLight.begin();
}

void loop() {
    signalLight.update();
}
