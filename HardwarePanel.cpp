#include "HardwarePanel.h"

HardwarePanel::HardwarePanel(const Pins& pins, InverterRelay& relay, BuzzerIgnoreControl& buzzerIgnore,
                             InverterLink& inverter)
    : _pins(pins), _relay(relay), _buzzerIgnore(buzzerIgnore), _inverter(inverter) {}

void HardwarePanel::begin() {
    pinMode(_pins.lockSwitch, INPUT_PULLUP);
    pinMode(_pins.muteSwitch, INPUT_PULLUP);
    pinMode(_pins.heartbeatLed, OUTPUT);
    pinMode(_pins.warningLed, OUTPUT);
    delay(5); // let the pull-ups settle

    // Take over the current positions, so a closed lock switch applies from
    // the first loop().
    _lockSwitch.closed = digitalRead(_pins.lockSwitch) == LOW;
    _muteSwitch.closed = digitalRead(_pins.muteSwitch) == LOW;
    _relay.setSwitchLock(_lockSwitch.closed);

    _loopSeenMs = millis();
    _timer.attach_ms(kTickMs, +[](HardwarePanel* panel) { panel->tick(); }, this);
}

void HardwarePanel::DebouncedInput::sample(bool raw) {
    if (raw == closed) {
        differing = 0;
        return;
    }
    if (++differing < kStableSamples) return;
    differing = 0;
    closed = raw;
}

void HardwarePanel::tick() {
    _ticks++;
    sampleInputs();
    driveLeds();
}

void HardwarePanel::driveLeds() {
    bool alive = millis() - _loopSeenMs < kLoopStaleMs;
    digitalWrite(_pins.heartbeatLed, alive && _ticks % kSlowPeriodTicks < kFlashTicks);

    const Warning warning = _warning;
    const uint32_t period = warning == Warning::Muted ? kSlowPeriodTicks : kFastPeriodTicks;
    digitalWrite(_pins.warningLed, warning != Warning::None && _ticks % period < kFlashTicks);
}

void HardwarePanel::sampleInputs() {
    _lockSwitch.sample(digitalRead(_pins.lockSwitch) == LOW);
    _muteSwitch.sample(digitalRead(_pins.muteSwitch) == LOW);
}

void HardwarePanel::update() {
    _relay.setSwitchLock(_lockSwitch.closed);

    // While it can't be applied, the warning LED keeps flashing fast.
    _buzzerIgnore.serviceMuteSwitch(_inverter, _muteSwitch.closed);

    _loopSeenMs = millis();
    if (!_buzzerIgnore.batteryLowAlarmActive()) {
        _warning = Warning::None;
    } else {
        _warning = _buzzerIgnore.ignoreActive() ? Warning::Muted : Warning::Beeping;
    }
}
