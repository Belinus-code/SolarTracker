#include <LittleFS.h>

#include "BuzzerIgnoreControl.h"
#include "EnergyLog.h"
#include "HardwarePanel.h"
#include "InverterLink.h"
#include "InverterRelay.h"
#include "MainsSensor.h"
#include "SelfMonitor.h"
#include "TrackerConfig.h"
#include "WebPortal.h"

// ----- Pin Definitions -----

constexpr uint8_t kMainsSensePin = 19;
constexpr uint8_t kInverterRelayPin = 18;
constexpr int8_t kInverterRxPin = 16;
constexpr int8_t kInverterTxPin = 17;
// Control box (see HardwarePanel.h)
constexpr HardwarePanel::Pins kPanelPins = {
    32, // lock switch
    33, // mute switch
    25, // heartbeat LED
    26, // warning LED
};

// ----- Subsystems -----

TrackerConfig config;
MainsSensor mainsSensor(kMainsSensePin);
InverterLink inverter(Serial2, kInverterRxPin, kInverterTxPin);
EnergyLog energyLog;
InverterRelay relay(kInverterRelayPin, mainsSensor, config);
BuzzerIgnoreControl buzzerIgnore;
HardwarePanel panel(kPanelPins, relay, buzzerIgnore, inverter);
SelfMonitor selfMonitor;
WebPortal webPortal(config, inverter, energyLog, relay, buzzerIgnore, selfMonitor);

uint32_t lastSampleMs = 0;

// Every failed query blocks loop() until it times out, which makes the website
// sluggish - so an inverter that stops answering is only asked now and then.
constexpr uint8_t kFailuresBeforeBackoff = 3;
constexpr uint32_t kBackoffCycleMs = 10000;
uint8_t failedPolls = 0;

void setup() {
    Serial.begin(115200);

    mainsSensor.begin();
    relay.begin();
    inverter.begin();
    panel.begin();

    if (!LittleFS.begin(true)) {
        Serial.println("LittleFS konnte nicht gemountet werden");
        return;
    }

    if (config.load()) {
        Serial.println("Config Loaded!");
    } else if (config.save()) {
        Serial.println("Config Saved!");
    } else {
        Serial.println("SaveConfig Error!");
    }

    relay.loadWebLock();
    buzzerIgnore.begin();
    energyLog.begin();
    webPortal.begin();
    selfMonitor.begin();
}

void loop() {
    // Every loop() pass (much denser than sampleCycleMs) so a brief mains
    // dropout within a period isn't missed - see EnergyLog::noteMainsOnline().
    energyLog.noteMainsOnline(mainsSensor.isOnline());

    const uint32_t cycleMs = failedPolls < kFailuresBeforeBackoff ? config.sampleCycleMs
                                                                  : max(config.sampleCycleMs, kBackoffCycleMs);
    if (millis() - lastSampleMs >= cycleMs) {
        lastSampleMs += cycleMs;
        // Don't try to make up for a long backlog with back-to-back queries.
        if (millis() - lastSampleMs >= 5 * cycleMs) lastSampleMs = millis();

        bool answered = true;
        if (config.samplingEnabled) {
            answered = inverter.poll();
            if (answered) {
                failedPolls = 0;
                const InverterReading& reading = inverter.lastReading();
                Serial.printf("SA: %f, SV: %f, BA: %f, BV: %f\n",
                               reading.solarCurrent, reading.solarVoltage,
                               reading.batteryCurrent, reading.batteryVoltage);
                // Only real readings - a repeated old one would look like data.
                energyLog.addSample(reading, config.sampleCycleMs);
            } else {
                Serial.println("Querry Failed!");
                if (failedPolls < kFailuresBeforeBackoff) failedPolls++;
            }
        }
        // Also while sampling is off, if muted - the buzzer has to get re-armed.
        if (answered && (config.samplingEnabled || buzzerIgnore.ignoreActive())) {
            buzzerIgnore.update(inverter, config.savingCycleMs);
        }
    }

    const bool periodSaved = energyLog.update(config.savingCycleMs, config.loggingEnabled);
    panel.update();
    relay.update();
    webPortal.update();
    selfMonitor.update(periodSaved, relay.pulsing(), mainsSensor.isOnline());
}
