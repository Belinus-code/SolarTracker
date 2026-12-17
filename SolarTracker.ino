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

    if (millis() - lastSampleMs >= config.sampleCycleMs) {
        lastSampleMs += config.sampleCycleMs;
        if (config.samplingEnabled) {
            if (inverter.poll()) {
                const InverterReading& reading = inverter.lastReading();
                Serial.printf("SA: %f, SV: %f, BA: %f, BV: %f\n",
                               reading.solarCurrent, reading.solarVoltage,
                               reading.batteryCurrent, reading.batteryVoltage);
            } else {
                Serial.println("Querry Failed!");
            }
            energyLog.addSample(inverter.lastReading(), config.sampleCycleMs);
        }
        // Also while sampling is off, if muted - the buzzer has to get re-armed.
        if (config.samplingEnabled || buzzerIgnore.ignoreActive()) {
            buzzerIgnore.update(inverter, config.savingCycleMs);
        }
    }

    const bool periodSaved = energyLog.update(config.savingCycleMs, config.loggingEnabled);
    panel.update();
    relay.update();
    webPortal.update();
    selfMonitor.update(periodSaved, relay.pulsing(), mainsSensor.isOnline());
}
