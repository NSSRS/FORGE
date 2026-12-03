#include "ArmSignalLight.h"

// USB bench sketch. Confirm separate 3.3 V active-high lamp inputs before
// selecting ArmSignalLight::OutputMode::ActiveHigh3V3.
ArmSignalLight signalLight(Serial);

void setup() {
    Serial.begin(115200);
    signalLight.begin();
}

void loop() {
    signalLight.update();
}
