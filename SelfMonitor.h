#pragma once

#include <Arduino.h>

// Restarts the ESP when part of it has stopped working while the rest of the
// code keeps running (which a plain watchdog wouldn't notice):
//  - a task of its own tests the device like a visitor would (web page, DNS,
//    access point) and restarts after three failures in a row,
//  - that task is itself watched by the hardware task watchdog,
//    The self-test only restarts once it has passed on this device at least
//    once, so a test that can't work here never causes a restart loop,
//  - a daily restart covers what can't be tested from inside, such as the
//    radio no longer transmitting.
// The relay drops during a restart, so the inverter stays on.
class SelfMonitor {
public:
    // Why the ESP started. Stored in /last_fault, so only ever append.
    enum class Reason : uint8_t {
        PowerOn, Website, Daily, WebServerDead, DnsDead, WifiDown, Watchdog, Crash, Brownout, Other
    };

    void begin(); // call at the end of setup(), once the web server is up

    // Call every loop(). periodSaved: EnergyLog just completed a period, so a
    // restart right now loses nothing.
    void update(bool periodSaved, bool relayBusy, bool mainsOnline);

    Reason bootReason() const { return _bootReason; }
    bool hasFault() const { return _hasFault; }
    Reason lastFault() const { return _lastFault; }
    uint32_t bootsSinceFault() const { return _bootsSinceFault; }
    static const char* describe(Reason reason);
    const char* selfTestStatus() const; // result of the latest check, for the website

    // Website switch for the self-test (not the daily restart), survives a
    // restart. Takes effect immediately even if it couldn't be persisted,
    // which is what the false return reports.
    bool setSelfTestEnabled(bool enabled);
    bool selfTestEnabled() const { return _enabled; }

private:
    static constexpr uint32_t kFirstCheckMs = 60UL * 1000;
    static constexpr uint32_t kCheckIntervalMs = 10UL * 60 * 1000;
    static constexpr uint32_t kRetryMs = 60UL * 1000;
    static constexpr uint8_t kMaxFailures = 3;
    static constexpr uint32_t kRepeatRestartMs = 60UL * 60 * 1000;
    static constexpr uint32_t kNetTimeoutMs = 15000; // loop() can be busy with the inverter for a while
    static constexpr uint32_t kWatchdogMs = 60000;
    static constexpr uint32_t kDailyRestartMs = 24UL * 60 * 60 * 1000;
    static constexpr uint32_t kForcedRestartMs = 2 * kDailyRestartMs;
    static constexpr const char* kFaultPath = "/last_fault";
    static constexpr const char* kProvenPath = "/selftest_ok"; // exists once a check has passed
    static constexpr const char* kDisabledPath = "/selftest_off"; // exists while switched off

    enum class Check : uint8_t { Pending, Passed, Failed };
    volatile Check _check = Check::Pending;
    volatile Reason _failedCheck = Reason::Other;
    volatile bool _provenBefore = false;
    volatile bool _enabled = true;

    Reason _bootReason = Reason::Other;
    Reason _lastFault = Reason::Other;
    bool _hasFault = false;
    uint32_t _bootsSinceFault = 0;

    void recordBoot();
    void run();
    bool passes(Reason& failed);
    bool webServerAnswers();
    bool dnsAnswers();
    static void restart(Reason reason);
};
