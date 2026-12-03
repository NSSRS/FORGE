#ifndef FORGE_ARM_SIGNAL_LIGHT_H
#define FORGE_ARM_SIGNAL_LIGHT_H

#include <Arduino.h>

class ArmSignalLight {
public:
    enum class OutputMode { Reserved, ActiveHigh3V3 };

    explicit ArmSignalLight(Stream &usb, OutputMode mode = OutputMode::Reserved)
        : port(usb), outputMode(mode) {}

    void begin() {
        if (outputMode != OutputMode::ActiveHigh3V3) return;
        for (int pin : {redPin, yellowPin, greenPin}) {
            pinMode(pin, OUTPUT);
            digitalWrite(pin, LOW);
        }
        setLamp(redPin);
    }

    void update() {
        const uint32_t now = millis();
        if (fresh && now - lastFrame >= timeoutMs) {
            fresh = false;
            frameIndex = 0;
        }
        for (unsigned count = 0; count < 32; count++) {
            const int byte = port.read();
            if (byte < 0) break;
            if (byte == 0xA5) {
                frameIndex = 1;
            } else if (frameIndex == 1 && (byte == 'R' || byte == 'Y' || byte == 'G')) {
                candidate = byte;
                frameIndex = 2;
            } else {
                if (frameIndex == 2 && byte == (candidate ^ 0xFF)) {
                    received = candidate;
                    lastFrame = now;
                    fresh = true;
                }
                frameIndex = 0;
            }
        }

        if (outputMode != OutputMode::ActiveHigh3V3) return;
        const char next = fresh ? received : 'R';
        if (next != displayed) {
            displayed = next;
            blinkAt = now;
            yellowOn = true;
        }
        if (displayed == 'Y') {
            const uint32_t halfCycles = (now - blinkAt) / 500u;
            blinkAt += halfCycles * 500u;
            if (halfCycles % 2u) yellowOn = !yellowOn;
            setLamp(yellowOn ? yellowPin : -1);
        } else {
            setLamp(displayed == 'G' ? greenPin : redPin);
        }
    }

private:
    // Lamp header pins IO25, IO32 and IO33. GPIO26 and GPIO27 belong to CRSF.
    static constexpr int redPin = 25;
    static constexpr int yellowPin = 32;
    static constexpr int greenPin = 33;
    static constexpr uint32_t timeoutMs = 300;

    void setLamp(int pin) {
        if (litPin == pin) return;
        if (litPin >= 0) digitalWrite(litPin, LOW);
        if (pin >= 0) digitalWrite(pin, HIGH);
        litPin = pin;
    }

    Stream &port;
    const OutputMode outputMode;
    int litPin = -1;
    char received = 'R', displayed = 'R';
    uint8_t candidate = 0, frameIndex = 0;
    uint32_t lastFrame = 0, blinkAt = 0;
    bool fresh = false, yellowOn = false;
};

#endif
