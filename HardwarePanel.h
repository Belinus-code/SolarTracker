#pragma once

#include <Arduino.h>
#include <Ticker.h>

#include "BuzzerIgnoreControl.h"
#include "InverterLink.h"
#include "InverterRelay.h"

// The hand-operated control box, for when the website can't be reached:
//   - lock switch   closed to GND: the ESP leaves the relay alone (inverter on)
//   - mute switch   closed to GND: buzzer muted, opened again: buzzer on
//   - heartbeat LED a short flash every 3 s as long as loop() is running
//   - warning LED   battery low: flashes twice a second, every 3 s once muted
// Both LEDs are active high (LED + series resistor to GND). "Inverter off" and
// "ESP off" are wired purely in hardware and don't show up here.
class HardwarePanel {
public:
    struct Pins {
        uint8_t lockSwitch;
        uint8_t muteSwitch;
        uint8_t heartbeatLed;
        uint8_t warningLed;
    };

    HardwarePanel(const Pins& pins, InverterRelay& relay, BuzzerIgnoreControl& buzzerIgnore, InverterLink& inverter);

    void begin();
    void update(); // call every loop()

private:
    // Inputs and LEDs are handled by a timer rather than from loop(), which
    // spends much of its time waiting for the inverter: that would stretch the
    // LED flashes.
    static constexpr uint32_t kTickMs = 10;
    static constexpr uint8_t kStableSamples = 5; // = 50 ms, rides out bounce and cable noise

    // LED timing in ticks - short flashes to keep the LEDs' draw minimal.
    static constexpr uint32_t kFlashTicks = 3;       // 30 ms on
    static constexpr uint32_t kSlowPeriodTicks = 300; // every 3 s (1 % duty)
    static constexpr uint32_t kFastPeriodTicks = 50;  // every 0.5 s (6 % duty)
    // loop() silent for longer than this = hanging, the heartbeat stops.
    static constexpr uint32_t kLoopStaleMs = 15000;

    enum class Warning : uint8_t { None, Beeping, Muted };

    struct DebouncedInput {
        volatile bool closed = false;
        uint8_t differing = 0;
        void sample(bool raw);
    };

    Pins _pins;
    InverterRelay& _relay;
    BuzzerIgnoreControl& _buzzerIgnore;
    InverterLink& _inverter;

    Ticker _timer;
    DebouncedInput _lockSwitch;
    DebouncedInput _muteSwitch;

    uint32_t _ticks = 0;
    volatile uint32_t _loopSeenMs = 0;
    volatile Warning _warning = Warning::None;

    void tick();
    void sampleInputs();
    void driveLeds();
};
