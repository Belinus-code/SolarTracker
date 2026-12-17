#include "InverterRelay.h"

#include <LittleFS.h>

InverterRelay::InverterRelay(uint8_t relayPin, const MainsSensor& mainsSensor, const TrackerConfig& config)
    : _relayPin(relayPin), _mainsSensor(mainsSensor), _config(config) {}

void InverterRelay::begin() {
    pinMode(_relayPin, OUTPUT);
}

void InverterRelay::setRelay(bool energized) {
    digitalWrite(_relayPin, energized ? HIGH : LOW);
}

bool InverterRelay::toggle(bool force) {
    if (locked() && !force) return false;
    _overrideActive = true;
    _overrideStartMs = millis();
    return true;
}

void InverterRelay::loadWebLock() {
    _webLocked = LittleFS.exists(kWebLockPath);
}

bool InverterRelay::setWebLock(bool locked) {
    if (locked && !_webLocked) _overrideActive = false;
    _webLocked = locked;
    if (!locked) {
        return !LittleFS.exists(kWebLockPath) || LittleFS.remove(kWebLockPath);
    }
    File file = LittleFS.open(kWebLockPath, FILE_WRITE);
    if (!file) return false;
    bool written = file.write('1') == 1;
    file.close();
    return written;
}

void InverterRelay::update() {
    uint32_t now = millis();

    // A running manual toggle wins over the lock: it was confirmed by the user.
    if (_overrideActive) {
        if (now - _overrideStartMs < _config.relayOverwriteDurationMs) {
            setRelay(true);
            return;
        }
        _overrideActive = false;
        setRelay(false);
        return;
    }

    if (locked()) {
        _isOffline = false; // unlocking starts the mains-lost delay from scratch
        setRelay(false);
        return;
    }

    if (!_mainsSensor.isOnline()) {
        if (!_isOffline) {
            _isOffline = true;
            _offlineSinceMs = now;
            Serial.println("I0");
            return;
        }

        uint32_t offDuration = now - _offlineSinceMs;
        if (offDuration < _config.inverterOffDurationMs) {
            setRelay(false);
        } else if (offDuration < _config.inverterOffDurationMs + _config.inverterRelayDurationMs) {
            setRelay(true);
        } else if (_config.cycleInverter) {
            uint32_t cyclePos = (offDuration - (_config.inverterOffDurationMs + _config.inverterRelayDurationMs)) % _config.inverterCycleDurationMs;
            setRelay(cyclePos >= _config.inverterCycleDurationMs - _config.inverterRelayDurationMs);
        } else {
            setRelay(false);
        }
    } else {
        setRelay(false);
        if (_isOffline) {
            _isOffline = false;
            Serial.println("I1");
        }
    }
}
