#ifndef FORGE_TEST_ARDUINO_H
#define FORGE_TEST_ARDUINO_H

#include <cstdint>
#include <deque>

constexpr int LOW = 0, HIGH = 1, OUTPUT = 1;
uint32_t millis();
void pinMode(int pin, int mode);
void digitalWrite(int pin, int level);

class Stream {
public:
    virtual ~Stream() = default;
    virtual int read() = 0;
};

class FakeSerial : public Stream {
public:
    void begin(int value) { baud = value; }
    int read() override {
        if (input.empty()) return -1;
        const int value = input.front();
        input.pop_front();
        return value;
    }
    std::deque<int> input;
    int baud = 0;
};

extern FakeSerial Serial;
#endif
