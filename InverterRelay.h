#pragma once

#include <Arduino.h>

#include "MainsSensor.h"
#include "TrackerConfig.h"

// Drives the relay that power-cycles the inverter when mains has been gone
// for a while, plus a manual momentary-toggle override for the web UI's
// "toggle" button. All durations come from the shared TrackerConfig, so a
// live config reload takes effect immediately.
//
// The relay's normally-closed contact replaces the inverter's on/off switch:
// relay de-energized (pin LOW) = inverter on. While locked - by the web UI or
// the hardware switch - the pin stays LOW, so the inverter stays on.
class InverterRelay {
public:
    InverterRelay(uint8_t relayPin, const MainsSensor& mainsSensor, const TrackerConfig& config);

    void begin();       // configures the relay pin as an output
    void loadWebLock(); // restores the web lock - call once LittleFS is mounted
    void update();      // call every loop()

    // Starts a momentary relay pulse, overriding the normal cycling logic
    // for relayOverwriteDurationMs. Used by the web UI's manual toggle.
    // While locked it only does so with force (the user confirmed it);
    // returns false otherwise.
    bool toggle(bool force);
    bool pulsing() const { return _overrideActive; } // a manual toggle is running

    // Web UI lock, survives a restart. Takes effect immediately even if it
    // couldn't be persisted, which is what the false return reports.
    bool setWebLock(bool locked);

    // Lock from the hardware switch - simply follows the switch position.
    void setSwitchLock(bool locked) {
        if (locked && !_switchLocked) _overrideActive = false;
        _switchLocked = locked;
    }

    bool webLocked() const { return _webLocked; }
    bool switchLocked() const { return _switchLocked; }
    bool locked() const { return _webLocked || _switchLocked; }

private:
    // Marker file: exists while the web lock is set. Kept out of config.bin,
    // whose fixed layout is shared with the web UI.
    static constexpr const char* kWebLockPath = "/relay_locked";

    uint8_t _relayPin;
    const MainsSensor& _mainsSensor;
    const TrackerConfig& _config;

    bool _isOffline = false;
    uint32_t _offlineSinceMs = 0;

    bool _overrideActive = false;
    uint32_t _overrideStartMs = 0;

    bool _webLocked = false;
    bool _switchLocked = false;

    void setRelay(bool energized);
};
