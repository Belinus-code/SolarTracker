#pragma once

#include <stdint.h>

#include "InverterLink.h"

// The inverter beeps continuously once the battery voltage drops too low
// (QPIWS's "Battery Low Alarm" bit), well before it actually cuts power -
// that only happens later if the voltage keeps dropping. The web UI's
// "Ignore Warning this time" button lets the user silence that beep for the
// current low-voltage episode; this class re-arms the buzzer automatically
// once the alarm has been continuously absent for a full logging cycle, so
// a *future* low-voltage episode beeps again instead of staying silenced
// forever.
//
// Note: on this hardware, the "Silence Buzzer" flag is inverted from what
// its name suggests - Disabled (false) is what actually stops the beeping,
// Enabled (true) is the normal/beeping state. Confirmed against the real
// device, not going by the protocol docs' naming.
class BuzzerIgnoreControl {
public:
    // Restores a mute that was still active before a restart - the inverter
    // keeps the flag, so without this nothing would ever re-enable its buzzer.
    // Call once LittleFS is mounted.
    void begin();

    // Call once every `sampleCycleMs` tick (i.e. the same cadence
    // SolarTracker.ino already polls QPIGS at), only while sampling is
    // enabled - issues one QPIWS query to check the battery-low alarm, and
    // re-enables the buzzer if the user had silenced it and the alarm has
    // now been away for longer than `quietPeriodMs`.
    void update(InverterLink& inverter, uint32_t quietPeriodMs);

    // "Ignore Warning this time" button: silences the buzzer right now.
    // Returns false if the command itself failed (timeout/CRC) - state is
    // left unchanged so the button can just be pressed again.
    bool activateIgnore(InverterLink& inverter);

    // Hardware mute switch, call every loop() with its position. On: muted,
    // and not re-armed automatically. Turned off again: the buzzer is
    // re-enabled. Sends a command only when something has to change, and then
    // at most one per cooldown, so a faulty switch or an unreachable inverter
    // can't keep the serial line busy.
    void serviceMuteSwitch(InverterLink& inverter, bool switchOn);

    // Whether the last successful QPIWS poll saw the battery-low alarm
    // active - the web UI shows the "Ignore Warning this time" button only
    // while this is true.
    bool batteryLowAlarmActive() const { return _batteryLowAlarmActive; }

    // Whether the user has silenced the buzzer and it hasn't been
    // automatically re-armed yet.
    bool ignoreActive() const { return _ignoreActive; }

private:
    static constexpr const char* kMutedPath = "/buzzer_muted";   // exists while muted
    static constexpr const char* kSwitchPath = "/buzzer_switch"; // exists while muted by the switch
    static constexpr uint32_t kCooldownMs = 10000;
    static constexpr uint32_t kRetryCooldownMs = 30000; // after a failed command

    bool setBuzzerMuted(InverterLink& inverter, bool muted);

    bool _switchOn = false;
    bool _mutedBySwitch = false;   // survives a restart, so switching off still re-enables
    bool _switchConfirmed = false; // inverter has acknowledged the switch's mute
    uint32_t _lastSwitchCommandMs = 0;
    uint32_t _switchCooldownMs = 0;

    bool _batteryLowAlarmActive = false;
    bool _ignoreActive = false;
    uint32_t _lastWarningSeenMs = 0;
};
