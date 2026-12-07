// Host-side checks of the actual sketch/header; no ESP32 or physical IO.
#include <array>
#include <cassert>
#include <iostream>
#include <tuple>
#include <vector>
#include "arm_signal_light.ino"

FakeSerial Serial;
static uint32_t clockMs = 0;
static std::array<int, 40> levels{};
static std::vector<std::tuple<char, int, int>> events;

uint32_t millis() { return clockMs; }
void pinMode(int pin, int mode) {
    assert(pin == 25 || pin == 32 || pin == 33);
    events.emplace_back('M', pin, mode);
}
void digitalWrite(int pin, int level) {
    assert(pin == 25 || pin == 32 || pin == 33);
    levels.at(pin) = level;
    events.emplace_back('W', pin, level);
    // Switching colors must turn the previous output off first.
    assert(levels[25] + levels[32] + levels[33] <= 1);
}
static void reset() {
    clockMs = 0;
    levels.fill(0);
    events.clear();
}
static void frame(FakeSerial &usb, ArmSignalLight &lamp, char color) {
    usb.input = {0xA5, color, color ^ 0xFF};
    lamp.update();
}
static void expect(int red, int yellow, int green) {
    assert(levels[25] == red && levels[32] == yellow && levels[33] == green);
}

int main() {
    // Compile and execute the shipped sketch: Reserved must never touch pins.
    reset();
    setup();
    Serial.input = {0xA5, 'G', 'G' ^ 0xFF};
    loop();
    clockMs = 1000;
    loop();
    assert(Serial.baud == 115200 && Serial.input.empty() && events.empty());

    reset();
    FakeSerial usb;
    ArmSignalLight lamp(usb, ArmSignalLight::OutputMode::ActiveHigh3V3);
    lamp.begin();
    expect(1, 0, 0);
    assert(events.size() == 7);
    int index = 0;
    for (const int pin : {25, 32, 33}) {
        assert(events[index++] == std::make_tuple('W', pin, LOW));
        assert(events[index++] == std::make_tuple('M', pin, OUTPUT));
    }
    frame(usb, lamp, 'G');
    expect(0, 0, 1);
    events.clear();
    frame(usb, lamp, 'R');
    expect(1, 0, 0);
    assert(events.size() == 2);
    assert(events[0] == std::make_tuple('W', 33, LOW));
    assert(events[1] == std::make_tuple('W', 25, HIGH));

    // Yellow stays at 1 Hz even with valid frame heartbeats.
    frame(usb, lamp, 'Y');
    expect(0, 1, 0);
    for (clockMs = 50; clockMs < 500; clockMs += 50) frame(usb, lamp, 'Y');
    frame(usb, lamp, 'Y');
    expect(0, 0, 0);
    for (clockMs = 550; clockMs <= 1000; clockMs += 50) frame(usb, lamp, 'Y');
    expect(0, 1, 0);

    // A fragmented valid frame is accepted; bad frames cannot renew freshness.
    clockMs = 1100;
    usb.input = {0x01, 0xA5}; lamp.update();
    usb.input = {'G'}; lamp.update();
    usb.input = {'G' ^ 0xFF}; lamp.update();
    expect(0, 0, 1);
    clockMs = 1399;
    usb.input = {0xA5, 'R', 0, 0xA5, 'X', 'X' ^ 0xFF}; lamp.update();
    expect(0, 0, 1);
    clockMs = 1400; lamp.update();
    expect(1, 0, 0);

    // Unsigned clock subtraction must preserve the 300 ms timeout over wrap.
    clockMs = UINT32_MAX - 100;
    frame(usb, lamp, 'G');
    clockMs += 299; lamp.update();
    expect(0, 0, 1);
    clockMs += 1; lamp.update();
    expect(1, 0, 0);
    std::cout << "Reserved sketch, startup, switching, blink, framing and timeout checks passed\n";
}
