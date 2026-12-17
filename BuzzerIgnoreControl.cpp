#include "BuzzerIgnoreControl.h"

#include <LittleFS.h>

namespace {

void setMarker(const char* path, bool present) {
    if (!present) {
        if (LittleFS.exists(path)) LittleFS.remove(path);
        return;
    }
    File file = LittleFS.open(path, FILE_WRITE);
    if (!file) return;
    file.write('1');
    file.close();
}

} // namespace

void BuzzerIgnoreControl::begin() {
    _ignoreActive = LittleFS.exists(kMutedPath);
    _mutedBySwitch = LittleFS.exists(kSwitchPath);
    _lastWarningSeenMs = millis();
}

void BuzzerIgnoreControl::update(InverterLink& inverter, uint32_t quietPeriodMs) {
    WarningStatusResponse warnings;
    if (!inverter.device().queryWarningStatus(warnings)) {
        // Keep the last known state rather than guessing on a failed poll -
        // matches how the rest of the codebase treats a timed-out query.
        return;
    }

    _batteryLowAlarmActive = warnings.batteryLowAlarm != 0;

    if (_batteryLowAlarmActive) {
        _lastWarningSeenMs = millis(); // still occurring - keep resetting the quiet timer
        return;
    }

    if (!_ignoreActive || _switchOn) return; // the switch holds the mute

    if (millis() - _lastWarningSeenMs > quietPeriodMs) {
        // Beeps again on the next episode. If this fails, _ignoreActive stays
        // true and it is retried on the next update() tick.
        setBuzzerMuted(inverter, false);
    }
}

bool BuzzerIgnoreControl::activateIgnore(InverterLink& inverter) {
    return setBuzzerMuted(inverter, true);
}

void BuzzerIgnoreControl::serviceMuteSwitch(InverterLink& inverter, bool switchOn) {
    _switchOn = switchOn;

    bool muteNeeded = switchOn && !_switchConfirmed;
    bool unmuteNeeded = !switchOn && _mutedBySwitch;
    if (!muteNeeded && !unmuteNeeded) return;
    if (millis() - _lastSwitchCommandMs < _switchCooldownMs) return;

    if (muteNeeded && !_mutedBySwitch) {
        // Noted before sending: if only the reply gets lost, switching off
        // must still re-enable the buzzer.
        _mutedBySwitch = true;
        setMarker(kSwitchPath, true);
    }

    // Unknown until acknowledged - a lost reply may still have changed the flag.
    _switchConfirmed = false;
    bool ok = setBuzzerMuted(inverter, muteNeeded);
    _lastSwitchCommandMs = millis();
    _switchCooldownMs = ok ? kCooldownMs : kRetryCooldownMs;
    if (!ok) return;

    _switchConfirmed = muteNeeded;
    if (!muteNeeded) {
        _mutedBySwitch = false;
        setMarker(kSwitchPath, false);
    }
}

bool BuzzerIgnoreControl::setBuzzerMuted(InverterLink& inverter, bool muted) {
    SetFlagsRequest req{};
    // Disabled is what silences the buzzer on this hardware - see the header.
    req.silenceBuzzer = muted ? AxpertFlagState::Disabled : AxpertFlagState::Enabled;
    if (!inverter.device().setFlags(req)) return false;

    _ignoreActive = muted;
    setMarker(kMutedPath, muted);
    // Baseline the quiet timer - overwritten by update() on its next tick if
    // the alarm is in fact still active right now.
    _lastWarningSeenMs = millis();
    return true;
}
