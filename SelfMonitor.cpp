#include "SelfMonitor.h"

#include <LittleFS.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_system.h>
#include <esp_task_wdt.h>

namespace {

// Survives a software restart, so the reason doesn't need a flash write from
// a system that is already misbehaving.
RTC_NOINIT_ATTR uint32_t rtcRestartReason;
constexpr uint32_t kRtcMagic = 0x51A70000;

bool isFault(SelfMonitor::Reason reason) {
    using R = SelfMonitor::Reason;
    return reason == R::WebServerDead || reason == R::DnsDead || reason == R::WifiDown || reason == R::Watchdog ||
           reason == R::Crash || reason == R::Brownout;
}

} // namespace

const char* SelfMonitor::describe(Reason reason) {
    switch (reason) {
        case Reason::PowerOn: return "Eingeschaltet oder ESP-Schalter";
        case Reason::Website: return "Neustart \u00fcber die Website";
        case Reason::Daily: return "T\u00e4glicher Neustart";
        case Reason::WebServerDead: return "Selbsttest: Webserver antwortete nicht";
        case Reason::DnsDead: return "Selbsttest: DNS antwortete nicht";
        case Reason::WifiDown: return "Selbsttest: WLAN-Accesspoint war weg";
        case Reason::Watchdog: return "Watchdog: ein Teil des Programms hing";
        case Reason::Crash: return "Programmabsturz";
        case Reason::Brownout: return "Spannungseinbruch";
        default: return "Unbekannt";
    }
}

bool SelfMonitor::setSelfTestEnabled(bool enabled) {
    _enabled = enabled;
    _check = Check::Pending; // an old result says nothing anymore
    if (enabled) return !LittleFS.exists(kDisabledPath) || LittleFS.remove(kDisabledPath);
    File file = LittleFS.open(kDisabledPath, FILE_WRITE);
    if (!file) return false;
    file.close();
    return true;
}

const char* SelfMonitor::selfTestStatus() const {
    if (!_enabled) return "deaktiviert";
    switch (_check) {
        case Check::Passed: return "OK";
        case Check::Failed: return describe(_failedCheck);
        default: return "noch nicht gepr\u00fcft";
    }
}

void SelfMonitor::begin() {
    recordBoot();
    _provenBefore = LittleFS.exists(kProvenPath);
    _enabled = !LittleFS.exists(kDisabledPath);

    // The default watchdog timeout (5 s) is shorter than a slow self-test.
    esp_task_wdt_config_t watchdog = {};
    watchdog.timeout_ms = kWatchdogMs;
    watchdog.idle_core_mask = 1 << 0; // keep watching core 0's idle task as before
    watchdog.trigger_panic = true;
    esp_task_wdt_reconfigure(&watchdog);

    xTaskCreate([](void* self) { static_cast<SelfMonitor*>(self)->run(); }, "selfmonitor", 6144, this, 1, nullptr);
}

void SelfMonitor::recordBoot() {
    if ((rtcRestartReason & 0xFFFF0000) == kRtcMagic) {
        _bootReason = static_cast<Reason>(rtcRestartReason & 0xFF);
    } else {
        switch (esp_reset_reason()) {
            case ESP_RST_POWERON: _bootReason = Reason::PowerOn; break;
            case ESP_RST_SW: _bootReason = Reason::Website; break;
            case ESP_RST_PANIC: _bootReason = Reason::Crash; break;
            case ESP_RST_INT_WDT:
            case ESP_RST_TASK_WDT:
            case ESP_RST_WDT: _bootReason = Reason::Watchdog; break;
            case ESP_RST_BROWNOUT: _bootReason = Reason::Brownout; break;
            default: _bootReason = Reason::Other; break;
        }
    }
    rtcRestartReason = 0;

    // Keep the last fault around - the next daily restart would otherwise hide it.
    if (isFault(_bootReason)) {
        _hasFault = true;
        _lastFault = _bootReason;
        _bootsSinceFault = 0;
    } else {
        File file = LittleFS.open(kFaultPath, FILE_READ);
        if (!file) return;
        _lastFault = static_cast<Reason>(file.parseInt());
        _bootsSinceFault = file.parseInt() + 1;
        _hasFault = true;
        file.close();
    }

    File file = LittleFS.open(kFaultPath, FILE_WRITE);
    if (!file) return;
    file.printf("%u %lu\n", (unsigned)_lastFault, (unsigned long)_bootsSinceFault);
    file.close();
}

void SelfMonitor::restart(Reason reason) {
    Serial.printf("Neustart: %s\n", describe(reason));
    rtcRestartReason = kRtcMagic | static_cast<uint32_t>(reason);
    ESP.restart();
}

void SelfMonitor::run() {
    esp_task_wdt_add(nullptr);

    uint32_t waitMs = kFirstCheckMs;
    uint8_t failures = 0;
    bool everPassed = false;

    for (;;) {
        for (uint32_t waited = 0; waited < waitMs; waited += 1000) {
            esp_task_wdt_reset();
            delay(1000);
        }

        if (!_enabled) {
            failures = 0;
            waitMs = kRetryMs; // look again whether it got switched back on
            continue;
        }

        Reason failed;
        const bool ok = passes(failed);
        if (!_enabled) continue; // switched off while the check was running
        if (ok) {
            _check = Check::Passed;
            failures = 0;
            everPassed = true;
            waitMs = kCheckIntervalMs;
            continue;
        }

        _failedCheck = failed;
        _check = Check::Failed;
        waitMs = kRetryMs;
        if (failures < kMaxFailures) failures++;
        if (failures < kMaxFailures) continue;

        // Never passed on this device - the test itself may be what's wrong.
        if (!_provenBefore && !everPassed) continue;

        // No restart loop: if restarting didn't help last time, wait an hour.
        bool restartDidNotHelp = isFault(_bootReason) && _bootReason == failed && !everPassed;
        if (restartDidNotHelp && millis() < kRepeatRestartMs) continue;

        restart(failed);
    }
}

bool SelfMonitor::passes(Reason& failed) {
    esp_task_wdt_reset();
    if (!(WiFi.getMode() & WIFI_AP) || WiFi.softAPIP() == IPAddress(0, 0, 0, 0)) {
        failed = Reason::WifiDown;
        return false;
    }
    if (!webServerAnswers()) {
        failed = Reason::WebServerDead;
        return false;
    }
    if (!dnsAnswers()) {
        failed = Reason::DnsDead;
        return false;
    }
    return true;
}

// Answered from loop(), so this also catches a hanging loop().
bool SelfMonitor::webServerAnswers() {
    WiFiClient client;
    esp_task_wdt_reset();
    if (!client.connect(WiFi.softAPIP(), 80, kNetTimeoutMs)) return false;
    client.print("GET /health HTTP/1.1\r\nHost: self\r\nConnection: close\r\n\r\n");

    String statusLine;
    const uint32_t start = millis();
    while (millis() - start < kNetTimeoutMs) {
        esp_task_wdt_reset();
        while (client.available()) {
            char c = client.read();
            if (c == '\n') {
                client.stop();
                return statusLine.indexOf(" 200") >= 0;
            }
            statusLine += c;
        }
        if (!client.connected()) break;
        delay(20);
    }
    client.stop();
    return false;
}

bool SelfMonitor::dnsAnswers() {
    // Query for the A record of "self.test".
    static const uint8_t query[] = {0x5A, 0x3C, 0x01, 0x00, 0, 1, 0, 0, 0, 0, 0, 0, 4, 's', 'e', 'l', 'f',
                                    4,    't',  'e',  's',  't', 0, 0, 1, 0, 1};
    esp_task_wdt_reset();
    WiFiUDP udp;
    if (!udp.beginPacket(WiFi.softAPIP(), 53)) return false;
    udp.write(query, sizeof(query));
    if (!udp.endPacket()) return false;

    const uint32_t start = millis();
    bool answered = false;
    while (!answered && millis() - start < kNetTimeoutMs) {
        esp_task_wdt_reset();
        uint8_t header[3];
        if (udp.parsePacket() >= 12 && udp.read(header, sizeof(header)) == sizeof(header)) {
            answered = header[0] == 0x5A && header[1] == 0x3C && (header[2] & 0x80); // our id, is a response
        }
        delay(20);
    }
    udp.stop();
    return answered;
}

void SelfMonitor::update(bool periodSaved, bool relayBusy, bool mainsOnline) {
    // Written here, not by the monitor task, to keep file access in loop().
    if (_check == Check::Passed && !_provenBefore) {
        File file = LittleFS.open(kProvenPath, FILE_WRITE);
        if (file) file.close();
        _provenBefore = true;
    }

    if (!periodSaved || millis() < kDailyRestartMs) return;

    // Prefer a quiet moment - with mains gone, the restart would also cause an
    // extra power-cycle of the inverter - but don't put it off forever.
    bool quiet = WiFi.softAPgetStationNum() == 0 && !relayBusy && mainsOnline;
    if (quiet || millis() >= kForcedRestartMs) restart(Reason::Daily);
}
