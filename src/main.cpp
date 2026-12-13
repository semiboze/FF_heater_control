#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "HeaterControl.h"
#include "OtaMaintenance.h"
#include "SensorOtaLock.h"
#include "SensorPacket.h"
#include "SensorConfig.h"
#include "EspNowWire.h"
#include "EspNowKeys.h"

using ffheater::ReceivedSensor;
struct ReceivedCommand { char text[80]; };
QueueHandle_t commandQueue = nullptr;
struct ConfigResult { ffheater::ConfigFrame frame; uint8_t mac[6]; };
QueueHandle_t radioQueue = nullptr;
// The former hard-coded peer MAC was not actually checked against received data.
// Deliberately fail closed: operator must register the verified sensor STA MAC.
uint8_t sensorMac[6] = {};
uint8_t nowRoot[16] = {};
bool nowKeyReady = false;
std::atomic<bool> nowPeerReady{false};
Preferences nowPrefs;
struct RadioRx {
    uint8_t sourceMac[6];
    uint8_t bytes[sizeof(ffnow::SampleFrame)];
    uint8_t size;
    uint32_t receivedAt;
};
struct RadioSession {
    uint64_t sensorNonce = 0, parentNonce = 0;
    uint32_t createdAt = 0;
    bool pending = false;
} radioSession;
uint64_t configSensorNonce = 0, configParentNonce = 0;


#define SERVICE_UUID     "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHAR_STATUS_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define CHAR_HISTORY_UUID "e93c15d4-f791-4bb1-9daf-88ae6f946be1"
#define CHAR_SENSOR_CONFIG_UUID "fd0c7757-0e61-45c5-9123-950f6c285c01"
#define CHAR_CMD_UUID    "8c772be5-e0d0-4251-bb5c-1f6874eb7310"
BLEServer* pServer = nullptr;
BLECharacteristic* pStatusChar = nullptr;
BLECharacteristic* pHistoryChar = nullptr;
std::atomic<bool> deviceConnected{false};
BLECharacteristic* pSensorConfigChar = nullptr;
ffheater::ConfigFrame pendingConfig{};
bool configPending = false;
uint32_t configCreatedAt = 0;
uint32_t configNextId = 0;
uint8_t configTargetMac[6] = {};
String configMessage = "CFG,UNKNOWN";
ffheater::SensorOtaLock sensorOtaLock;
uint8_t sensorFirmwareVersion = 0;
bool sensorOtaStorageReady = false;
uint32_t sensorOtaRequestId = 0;
uint64_t sensorOtaSensorNonce = 0, sensorOtaParentNonce = 0;

void configNotify(const String& message) {
    configMessage = message;
    if (!pSensorConfigChar) return;
    pSensorConfigChar->setValue(message.c_str());
    if (deviceConnected.load()) pSensorConfigChar->notify();
}

void configFail(const char* reason) {
    const uint32_t requestId = pendingConfig.requestId;
    configPending = false;
    configNotify("CFG,FAIL," + String(requestId) + "," + reason);
}


extern ffheater::Controller controller;
struct HistoryPoint { uint32_t at; int16_t room, duct; };
HistoryPoint history[61], snapshot[61];
uint8_t historyHead = 0, historyCount = 0, snapshotCount = 0, snapshotIndex = 0;
uint16_t snapshotId = 0;
uint32_t snapshotAt = 0, lastHistoryAt = 0, lastHistorySend = 0;
bool historyStarted = false, historySending = false;
constexpr int16_t HISTORY_MISSING = INT16_MIN;
int16_t historyValue(float value, bool valid) {
    if (!valid || !std::isfinite(value) || value < -3276.7f || value > 3276.7f) return HISTORY_MISSING;
    return static_cast<int16_t>(std::lround(value * 10));
}
void sampleHistory(uint32_t now) {
    if (historyStarted && now - lastHistoryAt < 60000UL) return;
    historyStarted = true; lastHistoryAt = now;
    history[historyHead] = {now, historyValue(controller.room.temperature, controller.roomValid(now)),
        historyValue(controller.duct.temperature, controller.ductValid(now))};
    historyHead = (historyHead + 1) % 61;
    if (historyCount < 61) ++historyCount;
}
void beginHistory(uint32_t now) {
    snapshotAt = now; snapshotCount = 0; snapshotIndex = 0; ++snapshotId;
    for (uint8_t i = 0; i < historyCount; ++i) {
        const auto &point = history[(historyHead + 61 - historyCount + i) % 61];
        if (now - point.at <= 3600000UL) snapshot[snapshotCount++] = point;
    }
    historySending = true; lastHistorySend = now - 100;
}
void sendHistory(uint32_t now) {
    if (!deviceConnected.load()) { historySending = false; return; }
    if (!historySending || now - lastHistorySend < 100) return;
    lastHistorySend = now;
    // Fixed 12-byte little-endian frame, within the default BLE MTU.
    uint8_t frame[12] = {1, uint8_t(snapshotId), uint8_t(snapshotId >> 8), snapshotIndex, snapshotCount};
    uint16_t age = 0; int16_t room = HISTORY_MISSING, duct = HISTORY_MISSING;
    if (snapshotIndex < snapshotCount) {
        const auto &point = snapshot[snapshotIndex];
        age = uint16_t((snapshotAt - point.at) / 1000); room = point.room; duct = point.duct;
    }
    frame[5] = uint8_t(age); frame[6] = uint8_t(age >> 8);
    frame[7] = uint8_t(room); frame[8] = uint8_t(uint16_t(room) >> 8);
    frame[9] = uint8_t(duct); frame[10] = uint8_t(uint16_t(duct) >> 8);
    frame[11] = 0;
    pHistoryChar->setValue(frame, sizeof(frame)); pHistoryChar->notify();
    if (snapshotCount == 0 || ++snapshotIndex >= snapshotCount) historySending = false;
}

bool oldDeviceConnected = false;

#ifdef TARGET_ESP32_S3
constexpr int PIN_ON = 1, PIN_OFF = 2, PIN_UP = 3, PIN_DOWN = 4;
#else
constexpr int PIN_ON = 25, PIN_OFF = 32, PIN_UP = 26, PIN_DOWN = 27;
#endif
enum ButtonType { BTN_ON, BTN_OFF, BTN_UP, BTN_DOWN };
struct ButtonPulse {
    int pin;
    const char* label;
    uint32_t startedAt;
    bool high;
    bool everSent;
};
ButtonPulse buttons[] = {{PIN_ON, "電源ON", 0, false, false}, {PIN_OFF, "電源OFF", 0, false, false},
                         {PIN_UP, "UP", 0, false, false}, {PIN_DOWN, "DOWN", 0, false, false}};

Preferences prefs;
ffheater::Controller controller;
ffheater::StartupDownSequence startupDown;
ffheater::OtaMaintenance ota;
bool persistedCooldown = false;

#ifdef TARGET_ESP32_S3
// GPIO2 is the OFF output on S3: never drive LED patterns on that same pin.
constexpr int PIN_LED = -1;
#else
constexpr int PIN_LED = 2;
#endif
void writeLed(bool high) { if (PIN_LED >= 0) digitalWrite(PIN_LED, high ? HIGH : LOW); }
enum LedPatternType { PATTERN_ON, PATTERN_OFF, PATTERN_UP, PATTERN_DOWN,
    PATTERN_AUTO, PATTERN_SETTING, PATTERN_BLE_CONN, PATTERN_EMERGENCY,
    PATTERN_BLE_DISCONN, PATTERN_COUNT };
const char* const patterns[] = {"o-o", "OO", "o-o", "O-o-O", "O-O-O", "o-O-o-O",
    "O-O", "o-o-o-O-O-O-o-o-o--o-o-o-O-O-O-o-o-o", "o-o-o-o-O"};
const char* activeSequence = "";
size_t currentStep = 0;
uint32_t lastChangeTime = 0;
bool patternRunning = false;

void startPattern(LedPatternType type) {
    if (type >= PATTERN_COUNT) return;
    activeSequence = patterns[type];
    currentStep = 0;
    patternRunning = true;
    lastChangeTime = millis();
}

void updateLedPattern() {
    if (!patternRunning) return;
    const char step = activeSequence[currentStep];
    if (step == '\0') {
        writeLed(false);
        patternRunning = false;
        return;
    }
    const uint32_t duration = step == 'O' ? 600 : 200;
    if (millis() - lastChangeTime >= duration) {
        lastChangeTime = millis();
        writeLed(step == 'O' || step == 'o');
        ++currentStep;
    }
}

bool triggerButton(ButtonType button) {
    if (button == BTN_OFF || button == BTN_ON) {
        // Never overlap a power command with a temperature command.
        startupDown.cancel();
        for (const auto temp : {BTN_UP, BTN_DOWN}) {
            digitalWrite(buttons[temp].pin, LOW);
            buttons[temp].high = false;
        }
    }
    if (button == BTN_OFF) {
        digitalWrite(PIN_ON, LOW);
        buttons[BTN_ON].high = false;
    }
    auto& pulse = buttons[button];
    if (pulse.high) return false;
    digitalWrite(pulse.pin, HIGH);
    pulse.high = true;
    pulse.startedAt = millis();
    pulse.everSent = true;
    startPattern(static_cast<LedPatternType>(button));
    Serial.println(pulse.label);
    return true;
}

void updateButtonPulses() {
    for (auto& pulse : buttons) {
        if (pulse.high && millis() - pulse.startedAt >= 200) {
            digitalWrite(pulse.pin, LOW);
            pulse.high = false;
        }
    }
}

void OnDataRecv(const uint8_t* mac, const uint8_t* bytes, int len) {
    // Wi-Fi callback: short MAC/length check + queue only. Never auto-add peers.
    if (!nowPeerReady || !radioQueue || !ffnow::allowedMac(mac, sensorMac) || !bytes ||
        len <= 0 || len > int(sizeof(RadioRx::bytes))) return;
    RadioRx rx{};
    memcpy(rx.sourceMac, mac, 6);
    rx.size = uint8_t(len);
    memcpy(rx.bytes, bytes, len);
    rx.receivedAt = millis();
    xQueueSend(radioQueue, &rx, 0);
}

class MyServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer*) override { deviceConnected.store(true); }
    void onDisconnect(BLEServer*) override { deviceConnected.store(false); }
};

class MyCallbacks : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic* characteristic) override {
        const auto value = characteristic->getValue();
        if (value.empty() || value.size() >= sizeof(ReceivedCommand::text)) return;
        ReceivedCommand command{};
        memcpy(command.text, value.data(), value.size());
        if (commandQueue) xQueueSend(commandQueue, &command, 0);
    }
};

bool validSettings(const ffheater::Settings& settings) {
    return settings.durationMinutes > 0 && settings.durationMinutes <= UINT32_MAX / 60000UL
        && ffheater::validPeriodicSettings(settings)
        && std::isfinite(settings.onTemperature) && std::isfinite(settings.offTemperature)
        && settings.onTemperature < settings.offTemperature
        && std::isfinite(settings.ductRise) && settings.ductRise >= 0.1f && settings.ductRise <= 30.0f
        && settings.ignitionSeconds >= 1 && settings.ignitionSeconds <= ffheater::MAX_IGNITION_SECONDS
        && settings.maxIgnitionAttempts >= 1 && settings.maxIgnitionAttempts <= ffheater::IGNITION_ATTEMPTS_LIMIT
        && settings.cooldownSeconds >= ffheater::MIN_COOLDOWN_SECONDS
        && settings.cooldownSeconds <= ffheater::MAX_COOLDOWN_SECONDS
        && settings.startupDownCount <= 30;
}

void acknowledge(const char* command, bool accepted) {
    if (!deviceConnected.load()) return;
    String response = accepted ? "ACK," : "ERR,";
    response += command;
    pStatusChar->setValue(response.c_str());
    pStatusChar->notify();
}

void mergeEffect(ffheater::Command incoming, ffheater::Command& effect) {
    if (incoming == ffheater::Command::OFF || effect == ffheater::Command::NONE) effect = incoming;
}

bool outputsIdle() {
    for (const auto& pulse : buttons) if (pulse.high) return false;
    return startupDown.remaining() == 0;
}
bool canStartOta(uint32_t now) {
    return !sensorOtaLock.locked() && ota.configured() && ota.supported() && !ota.active() &&
        controller.canEnterMaintenance(now) && outputsIdle();
}
bool canStartSensorOta(uint32_t now) {
    return sensorOtaStorageReady && nowPeerReady && !sensorOtaLock.locked() && !ota.active() &&
        controller.canEnterMaintenance(now) && outputsIdle();
}
bool canReleaseSensorOta(uint32_t now) {
    return sensorOtaStorageReady && sensorOtaLock.canRelease() && controller.canEnterMaintenance(now) &&
        controller.roomValid(now) && controller.ductValid(now) && outputsIdle();
}
bool persistSensorOtaLock(bool value) {
    return sensorOtaStorageReady && prefs.putBool("sensorotalock", value) == 1 &&
        prefs.getBool("sensorotalock", !value) == value;
}
void handleCommands(uint32_t now, ffheater::Command& effect) {
    ReceivedCommand received{};
    while (xQueueReceive(commandQueue, &received, 0) == pdTRUE) {
        const String value(received.text);
        bool accepted = true;
        if (ota.active()) {
            // Only STOP (also cancels OTA), cancel and read-only history are allowed.
            if (value == "A,0" || value == "B,1" || value == "B,STOP") {
                ota.cancel();
                mergeEffect(controller.stopByUser(now), effect);
            } else if (value == "O,0") ota.cancel();
            else if (value == "H,1") beginHistory(now);
            else accepted = false;
        } else if (sensorOtaLock.locked()) {
            // Keep STOP effective, but neither STOP nor timeout unlocks heating.
            if (value == "A,0" || value == "B,1" || value == "B,STOP") {
                sensorOtaLock.cancelQueue();
                mergeEffect(controller.stopByUser(now), effect);
            } else if (value == "Q,0") sensorOtaLock.cancelQueue();
            else if (value == "Q,2") {
                accepted = effect == ffheater::Command::NONE && canReleaseSensorOta(now) && persistSensorOtaLock(false);
                if (accepted) sensorOtaLock.release();
            } else if (value == "H,1") beginHistory(now);
            else accepted = false;
        } else if (value == "Q,1") {
            accepted = effect == ffheater::Command::NONE && canStartSensorOta(now) && persistSensorOtaLock(true);
            if (accepted) {
                if (configPending) configFail("OTA_CANCELLED");
                sensorOtaLock.begin(now);
            }
        } else if (value == "O,1") {
            accepted = effect == ffheater::Command::NONE && canStartOta(now);
            if (accepted) {
                // Do not wait for a sleeping/offline child. A previously sent
                // SET may already have reached it; require readback after OTA.
                if (configPending) configFail("OTA_CANCELLED");
                accepted = ota.start(now);
            }
        } else if (value == "C,GET" || value == "C,RESET" || value.startsWith("C,SET,")) {
            accepted = nowPeerReady && !configPending;
            if (accepted) {
                ffheater::ConfigFrame next{};
                next.op = value == "C,GET" ? ffheater::CONFIG_GET : ffheater::CONFIG_SET;
                if (value.startsWith("C,SET,")) {
                    int room = 0, duct = 0, sleep = 0;
                    char trailing = 0;
                    const int matched = sscanf(received.text, "C,SET,%d,%d,%d%c",
                                               &room, &duct, &sleep, &trailing);
                    accepted = matched == 3 && room >= -30 && room <= 30 &&
                               duct >= -30 && duct <= 30 && sleep >= 0 && sleep <= 65535;
                    if (accepted) {
                        next.roomTenths = static_cast<int16_t>(room);
                        next.ductTenths = static_cast<int16_t>(duct);
                        next.sleepSeconds = static_cast<uint16_t>(sleep);
                        accepted = ffheater::validConfig(next);
                    }
                } else if (value == "C,RESET") {
                    next.roomTenths = 0; next.ductTenths = 0; next.sleepSeconds = 60;
                }
                if (accepted && next.op == ffheater::CONFIG_SET &&
                    (controller.active() || controller.state() != ffheater::HeaterState::OFF))
                    accepted = false;
                if (accepted) {
                    ++configNextId;
                    if (configNextId == 0) ++configNextId;
                    next.requestId = configNextId;
                    pendingConfig = next;
                    configPending = true;
                    configCreatedAt = now;
                    configNotify("CFG,WAIT," + String(next.requestId));
                }
            }
        } else if (value == "H,1") {
            beginHistory(now);
        } else if (value == "A,0" || value == "B,1" || value == "B,STOP") {
            mergeEffect(controller.stopByUser(now), effect);
        } else if (value == "W,0") {
            accepted = effect == ffheater::Command::NONE && !buttons[BTN_ON].high &&
                !buttons[BTN_OFF].high && controller.releaseCooldown(now);
        } else if (value == "A,1" || value.startsWith("A,1,")) {
            // A fault/stop and an already queued start must not cancel out.
            unsigned long delayMinutes = 0;
            char trailing = 0;
            const bool hasDelay = value != "A,1";
            const int matched = hasDelay ? sscanf(received.text, "A,1,%lu%c", &delayMinutes, &trailing) : 0;
            accepted = effect != ffheater::Command::OFF &&
                (!hasDelay || (matched == 1 && delayMinutes <= ffheater::MAX_AUTO_START_DELAY_MINUTES));
            if (accepted) {
                accepted = controller.scheduleAuto(now, static_cast<uint32_t>(delayMinutes));
                if (accepted) startPattern(PATTERN_AUTO);
            }
        } else if (value == "A,2") {
            // Release automatic control without changing the current output.
            controller.releaseAuto();
            startPattern(PATTERN_SETTING);
        } else if (value == "B,0") {
            if (effect == ffheater::Command::OFF || buttons[BTN_OFF].high ||
                (controller.active() && controller.cooldownActive(now))) accepted = false;
            else {
                controller.recordManualOn(now);
                mergeEffect(ffheater::Command::ON, effect);
            }
        } else if (value == "B,2" || value == "B,3") {
            // A deliberate manual adjustment takes over from the startup sequence.
            const auto button = value == "B,2" ? BTN_UP : BTN_DOWN;
            accepted = effect == ffheater::Command::NONE && !buttons[BTN_ON].high &&
                !buttons[BTN_OFF].high && !buttons[BTN_UP].high && !buttons[BTN_DOWN].high;
            if (accepted) { startupDown.cancel(); accepted = triggerButton(button); }
        } else if (value.startsWith("S,")) {
            // The original eight-field S command remains accepted so an old
            // HTML page can still change temperature settings. New pages add
            // mode, cycle minutes, ON minutes and sensor-fault migration.
            ffheater::Settings settings = controller.settings;
            unsigned long duration = 0, ignitionSeconds = 0, maxAttempts = 0, cooldownSeconds = 0, startupDownCount = 0;
            unsigned long operationMode = 0, periodicCycleMinutes = 0,
                          periodicOnMinutes = 0, sensorFaultPeriodic = 0;
            char extra = 0;
            const int fields = sscanf(received.text,
                "S,%lu,%f,%f,%f,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu%c", &duration,
                &settings.onTemperature, &settings.offTemperature, &settings.ductRise,
                &ignitionSeconds, &maxAttempts, &cooldownSeconds, &startupDownCount,
                &operationMode, &periodicCycleMinutes, &periodicOnMinutes,
                &sensorFaultPeriodic, &extra);
            settings.durationMinutes = duration;
            settings.ignitionSeconds = ignitionSeconds;
            settings.cooldownSeconds = cooldownSeconds;
            if (maxAttempts <= ffheater::IGNITION_ATTEMPTS_LIMIT)
                settings.maxIgnitionAttempts = static_cast<uint8_t>(maxAttempts);
            if (startupDownCount <= 30) settings.startupDownCount = static_cast<uint8_t>(startupDownCount);
            if (fields == 12) {
                if (operationMode <= 1) settings.operationMode = static_cast<ffheater::OperationMode>(operationMode);
                settings.periodicCycleMinutes = periodicCycleMinutes;
                settings.periodicOnMinutes = periodicOnMinutes;
                settings.sensorFaultPeriodic = sensorFaultPeriodic == 1;
            }
            accepted = (fields == 8 || fields == 12) && startupDownCount <= 30 && maxAttempts >= 1 &&
                maxAttempts <= ffheater::IGNITION_ATTEMPTS_LIMIT &&
                (fields != 12 || (operationMode <= 1 && sensorFaultPeriodic <= 1)) && validSettings(settings);
            if (accepted) {
                controller.settings = settings;
                if (settings.cooldownSeconds == 0) controller.cancelCooldown();
                prefs.putInt("duration", settings.durationMinutes);
                prefs.putFloat("ontemp", settings.onTemperature);
                prefs.putFloat("offtemp", settings.offTemperature);
                // New key: old rise-from-baseline settings must not migrate silently.
                prefs.putFloat("ductdiff", settings.ductRise);
                prefs.putUInt("ignsec", settings.ignitionSeconds);
                prefs.putUChar("ignmax", settings.maxIgnitionAttempts);
                prefs.putUInt("coolsec", settings.cooldownSeconds);
                prefs.putUChar("startdown", settings.startupDownCount);
                prefs.putUChar("opmode", static_cast<uint8_t>(settings.operationMode));
                prefs.putUInt("cyclemin", settings.periodicCycleMinutes);
                prefs.putUInt("periodon", settings.periodicOnMinutes);
                prefs.putBool("sensperiod", settings.sensorFaultPeriodic);
                startPattern(PATTERN_SETTING);
            }
        } else accepted = false;
        acknowledge(received.text, accepted);
    }
}

void handleBLEConnection() {
    const bool connected = deviceConnected.load();
    if (connected == oldDeviceConnected) return;
    startPattern(connected ? PATTERN_BLE_CONN : PATTERN_BLE_DISCONN);
    if (!connected) pServer->getAdvertising()->start();
    oldDeviceConnected = connected;
}

uint32_t lastNotifyTime = 0;
long outputAgeSeconds(ButtonType button) {
    return buttons[button].everSent ? static_cast<long>((millis() - buttons[button].startedAt) / 1000UL) : -1L;
}

void handleBLENotify(uint32_t now) {
    if (!deviceConnected.load() || now - lastNotifyTime < 2000) return;
    lastNotifyTime = now;
    const auto& settings = controller.settings;
    // R fields 0..10 are unchanged; fields 11..17 add sensor/fallback details.
    char message[320];
    snprintf(message, sizeof(message),
        "R,%.1f,%.1f,%u,%u,%lu,%lu,%.1f,%.1f,%.1f,%lu,%u,%u,%u,%ld,%u,%u,%lu,%lu,%u,%u,%lu,%ld,%ld,%ld,%u,%u,%u,%u,%u,%lu,%u,%u,%u,%u,%u,%u,%lu,%lu,%lu,%ld,%u,%u,%u,%u,%lu",
        controller.roomValid(now) ? controller.room.temperature : NAN,
        controller.ductValid(now) ? controller.duct.temperature : NAN,
        controller.active() ? 1U : 0U, static_cast<unsigned>(controller.state()),
        static_cast<unsigned long>(controller.autoRemainingSeconds(now)),
        static_cast<unsigned long>(settings.durationMinutes),
        settings.onTemperature, settings.offTemperature, settings.ductRise,
        static_cast<unsigned long>(controller.dataAgeSeconds(now)),
        controller.roomValid(now) ? 1U : 0U, controller.ductValid(now) ? 1U : 0U,
        static_cast<unsigned>(controller.mode(now)),
        static_cast<long>(controller.fallbackRemainingSeconds(now)),
        static_cast<unsigned>(controller.ignitionAttempts()),
        static_cast<unsigned>(controller.stopReason()),
        static_cast<unsigned long>(controller.cooldownRemainingSeconds(now)),
        static_cast<unsigned long>(settings.ignitionSeconds),
        static_cast<unsigned>(settings.maxIgnitionAttempts),
        static_cast<unsigned>(ffheater::STATUS_COMPAT_VERSION),
        static_cast<unsigned long>(settings.cooldownSeconds),
        static_cast<long>(controller.ignitionRemainingSeconds(now)),
        outputAgeSeconds(BTN_ON), outputAgeSeconds(BTN_OFF),
        controller.canReleaseCooldown(now) && !buttons[BTN_ON].high && !buttons[BTN_OFF].high ? 1U : 0U,
        static_cast<unsigned>(settings.startupDownCount), static_cast<unsigned>(startupDown.remaining()),
        ota.state(), canStartOta(now) ? 1U : 0U,
        static_cast<unsigned long>(ota.remainingSeconds(now)),
        static_cast<unsigned>(sensorOtaLock.state()), canStartSensorOta(now) ? 1U : 0U,
        canReleaseSensorOta(now) ? 1U : 0U, static_cast<unsigned>(sensorFirmwareVersion),
        static_cast<unsigned>(controller.operationMode(now)), controller.periodicFallback() ? 1U : 0U,
        static_cast<unsigned long>(controller.periodicCycleMinutes()),
        static_cast<unsigned long>(controller.periodicOnMinutes()),
        static_cast<unsigned long>(controller.periodicOffMinutes()),
        static_cast<long>(controller.periodicSwitchRemainingSeconds(now)),
        controller.sensorFaultPeriodicEnabled() ? 1U : 0U,
        static_cast<unsigned>(ffheater::STATUS_COMPAT_FIRMWARE_VERSION),
        static_cast<unsigned>(ffheater::FIRMWARE_VERSION),
        controller.autoStartPending() ? 1U : 0U,
        static_cast<unsigned long>(controller.autoStartRemainingSeconds(now)));
    pStatusChar->setValue(message);
    pStatusChar->notify();
}

// USB serial configuration is local-only. Secret and MAC are never taken over BLE.
String nowSerialLine;
bool resetArmed = false;
uint32_t resetArmedAt = 0;
void printMac(const uint8_t* mac) {
    for (int i = 0; i < 6; ++i) {
        if (i) Serial.print(':');
        if (mac[i] < 16) Serial.print('0');
        Serial.print(mac[i], HEX);
    }
}
bool heaterStoppedForKeyChange() {
    return !controller.active() && !controller.autoStartPending() &&
           controller.state() == ffheater::HeaterState::OFF &&
           !buttons[BTN_ON].high;
}
void newNowKey() {
    if (!heaterStoppedForKeyChange()) { Serial.println("ERROR: stop heater first"); return; }
    uint8_t next[16] = {};
    ffnow::randomBytes(next, sizeof(next));
    if (!ffnow::saveKey(nowPrefs, next)) { Serial.println("ERROR: NVS save failed"); return; }
    ffnow::printKeyOnce(next);
    memcpy(nowRoot, next, sizeof(next));
    nowKeyReady = true;
    if (nowPeerReady) { nowPeerReady = false; esp_now_deinit(); }
    Serial.println("Saved. Enter NOW APPLY to restart. Update sensor key too.");
    memset(next, 0, sizeof(next));
}
void handleNowCommand(const String& command) {
    if (ota.active()) { Serial.println("OTA maintenance active; use BLE cancel or wait"); return; }
    if (sensorOtaLock.locked() && command != "OTA STATUS" && command != "NOW STATUS") {
        Serial.println("Sensor OTA lock active; restore telemetry and release in BLE UI"); return;
    }
    if (command == "OTA STATUS") {
        Serial.printf("OTA password: %s / partitions: %s\n", ota.configured() ? "SET" : "NOT SET", ota.supported() ? "READY" : "UNSUPPORTED");
    } else if (command == "OTA INIT" || command == "OTA RESET") {
        if (!heaterStoppedForKeyChange() || !outputsIdle()) { Serial.println("ERROR: stop heater first"); return; }
        if (command == "OTA INIT" && ota.configured()) { Serial.println("OTA password already set; use OTA RESET to replace it"); return; }
        char password[25]{};
        snprintf(password, sizeof(password), "%08lx%08lx%08lx",
            static_cast<unsigned long>(esp_random()), static_cast<unsigned long>(esp_random()), static_cast<unsigned long>(esp_random()));
        if (prefs.putString("otapass", password) != 24) { Serial.println("ERROR: OTA password save failed"); return; }
        ota.configure(String(password));
        Serial.printf("OTA password (save locally, shown once): %s\n", password);
        memset(password, 0, sizeof(password));
    } else if (command == "NOW STATUS") {
        Serial.print("ESP-NOW key: "); Serial.println(nowKeyReady ? "SET" : "NOT SET");
        Serial.print("Sensor MAC: ");
        if (nowPrefs.getBytesLength("sensor") == 6) { printMac(sensorMac); Serial.println(); }
        else Serial.println("NOT SET");
        Serial.print("Encrypted peer: "); Serial.println(nowPeerReady ? "READY" : "INACTIVE");
    } else if (command == "NOW INIT") {
        if (nowKeyReady) { Serial.println("Already initialized. Use NOW RESET for new key."); return; }
        newNowKey();
    } else if (command == "NOW RESET") {
        if (!heaterStoppedForKeyChange()) { Serial.println("ERROR: heater not stopped"); return; }
        resetArmed = true; resetArmedAt = millis();
        Serial.println("Confirm within 20s: NOW CONFIRM RESET (old key will stop working)");
    } else if (command == "NOW CONFIRM RESET") {
        if (!resetArmed || millis() - resetArmedAt > 20000) {
            Serial.println("ERROR: confirmation expired"); return;
        }
        resetArmed = false;
        newNowKey();
    } else if (command.startsWith("NOW SENSOR ")) {
        if (!heaterStoppedForKeyChange()) { Serial.println("ERROR: stop heater first"); return; }
        uint8_t mac[6] = {};
        if (!ffnow::parseMac(command.c_str() + 11, mac)) {
            Serial.println("ERROR: enter MAC as AA:BB:CC:DD:EE:FF"); return;
        }
        if (nowPrefs.putBytes("sensor", mac, 6) != 6) {
            Serial.println("ERROR: NVS MAC save failed"); return;
        }
        if (nowPeerReady) { nowPeerReady = false; esp_now_deinit(); }
        memcpy(sensorMac, mac, 6);
        Serial.println("Sensor MAC saved. Enter NOW APPLY to restart.");
    } else if (command == "NOW APPLY") {
        if (!heaterStoppedForKeyChange()) { Serial.println("ERROR: heater not stopped"); return; }
        Serial.println("Restarting controller..."); Serial.flush(); delay(100); ESP.restart();
    } else if (command.length()) Serial.println("Commands: NOW STATUS / NOW INIT / NOW RESET / NOW CONFIRM RESET / NOW SENSOR <MAC> / NOW APPLY");
}
void pollNowSerial() {
    while (Serial.available()) {
        char c = char(Serial.read());
        if (c == '\r') continue;
        if (c == '\n') {
            handleNowCommand(nowSerialLine);
            nowSerialLine = "";
        } else if (c >= 32 && c <= 126 && nowSerialLine.length() < 90) nowSerialLine += c;
    }
}
void handleRadioPackets() {
    RadioRx rx{};
    while (xQueueReceive(radioQueue, &rx, 0) == pdTRUE) {
        ffnow::HelloFrame hello{};
        if (ffnow::parse(rx.bytes, rx.size, hello, ffnow::HELLO)) {
            if (!hello.sensorNonce) continue;
            radioSession.sensorNonce = hello.sensorNonce;
            radioSession.parentNonce = ffnow::nonce();
            radioSession.createdAt = millis();
            radioSession.pending = true;
            ffnow::ChallengeFrame challenge{};
            challenge.sensorNonce = radioSession.sensorNonce;
            challenge.parentNonce = radioSession.parentNonce;
            esp_now_send(sensorMac, reinterpret_cast<const uint8_t*>(&challenge), sizeof(challenge));
            continue;
        }
        ffnow::SampleFrame sample{};
        if (ffnow::parse(rx.bytes, rx.size, sample, ffnow::SAMPLE)) {
            if (!radioSession.pending || millis() - radioSession.createdAt > 8000 ||
                !ffnow::matchesChallenge(sample.sensorNonce, sample.parentNonce,
                    radioSession.sensorNonce, radioSession.parentNonce)) continue;
            // Consume challenge exactly once, BEFORE decoding temperature.
            radioSession.pending = false;
            ReceivedSensor packet{};
            if (!ffheater::decodeSensorPacket(rx.sourceMac, sample.sensorData,
                sizeof(sample.sensorData), rx.receivedAt, packet)) continue;
            Serial.printf("Encrypted sensor RX room=%.1f duct=%.1f\n",
                packet.data.roomTemp, packet.data.ductTemp);
            controller.receive(packet.data.roomTemp, packet.data.ductTemp, packet.receivedAt);
            if (sensorOtaLock.locked()) {
                const uint32_t now = millis();
                sensorOtaLock.tick(now);
                if (sensorOtaLock.queued()) {
                    // A fresh hot reading can veto a previously queued request.
                    if (!controller.canEnterMaintenance(now) || !outputsIdle()) {
                        sensorOtaLock.cancelQueue();
                        continue;
                    }
                    ffnow::ConfigSecureFrame request{};
                    request.kind = ffnow::CONFIG;
                    request.sensorNonce = sample.sensorNonce;
                    request.parentNonce = sample.parentNonce;
                    request.config.op = ffheater::CONFIG_OTA;
                    if (++configNextId == 0) ++configNextId;
                    request.config.requestId = configNextId;
                    if (esp_now_send(sensorMac, reinterpret_cast<const uint8_t*>(&request), sizeof(request)) == ESP_OK) {
                        sensorOtaRequestId = configNextId;
                        sensorOtaSensorNonce = sample.sensorNonce;
                        sensorOtaParentNonce = sample.parentNonce;
                        // No automatic retry after enqueue: missing ACK is ambiguous.
                        sensorOtaLock.sent();
                    }
                } else {
                    sensorOtaLock.sample(std::isfinite(packet.data.roomTemp) && std::isfinite(packet.data.ductTemp));
                }
                continue;
            }
            if (configPending && millis() - configCreatedAt < 600000UL) {
                if (pendingConfig.op == ffheater::CONFIG_SET &&
                    (controller.active() || controller.state() != ffheater::HeaterState::OFF)) {
                    configFail("NOT_OFF");
                } else {
                    ffnow::ConfigSecureFrame request{};
                    request.kind = ffnow::CONFIG;
                    request.sensorNonce = sample.sensorNonce;
                    request.parentNonce = sample.parentNonce;
                    request.config = pendingConfig;
                    const esp_err_t tx = esp_now_send(sensorMac,
                        reinterpret_cast<const uint8_t*>(&request), sizeof(request));
                    if (tx == ESP_OK) {
                        configSensorNonce = sample.sensorNonce;
                        configParentNonce = sample.parentNonce;
                        memcpy(configTargetMac, sensorMac, 6);
                    }
                }
            }
            continue;
        }
        ffnow::ConfigSecureFrame report{};
        if (ffnow::parse(rx.bytes, rx.size, report, ffnow::REPORT)) {
            if (sensorOtaLock.locked()) {
                const auto& c = report.config;
                if (sensorOtaLock.state() == ffheater::SensorOtaLock::SENT &&
                    report.sensorNonce == sensorOtaSensorNonce && report.parentNonce == sensorOtaParentNonce &&
                    c.requestId == sensorOtaRequestId && c.magic == ffheater::CONFIG_MAGIC &&
                    c.version == ffheater::CONFIG_VERSION && c.op == ffheater::CONFIG_REPORT) {
                    sensorFirmwareVersion = c.reserved;
                    sensorOtaLock.report(c.status == ffheater::CONFIG_OTA_READY);
                }
                continue;
            }
            if (!configPending || report.sensorNonce != configSensorNonce ||
                report.parentNonce != configParentNonce ||
                report.config.requestId != pendingConfig.requestId ||
                !ffnow::allowedMac(rx.sourceMac, configTargetMac) ||
                report.config.magic != ffheater::CONFIG_MAGIC ||
                report.config.version != ffheater::CONFIG_VERSION ||
                report.config.op != ffheater::CONFIG_REPORT) continue;
            const auto& c = report.config;
            sensorFirmwareVersion = c.reserved;
            if (c.status == ffheater::CONFIG_OK && ffheater::validConfig(c) &&
                (pendingConfig.op == ffheater::CONFIG_GET ||
                (c.roomTenths == pendingConfig.roomTenths &&
                 c.ductTenths == pendingConfig.ductTenths &&
                 c.sleepSeconds == pendingConfig.sleepSeconds))) {
                configPending = false;
                configNotify("CFG,DONE," + String(c.requestId) + "," + String(c.roomTenths) +
                    "," + String(c.ductTenths) + "," + String(c.sleepSeconds));
            } else configFail(c.status == ffheater::CONFIG_SAVE_ERROR ? "SAVE" :
                    c.status == ffheater::CONFIG_BAD_VALUE ? "VALUE" : "MISMATCH");
        }
    }
}
void setup() {
    Serial.begin(115200);
    if (PIN_LED >= 0) pinMode(PIN_LED, OUTPUT);
    writeLed(false);
    for (auto& pulse : buttons) {
        pinMode(pulse.pin, OUTPUT);
        digitalWrite(pulse.pin, LOW);
    }
    commandQueue = xQueueCreate(8, sizeof(ReceivedCommand));
    radioQueue = xQueueCreate(8, sizeof(RadioRx));
    if (!commandQueue || !radioQueue) {
        Serial.println("Queue allocation failed; outputs remain OFF");
        while (true) delay(1000);
    }

    sensorOtaStorageReady = prefs.begin("heater-config", false);
    // On NVS failure fail closed. On reboot an outstanding request remains locked.
    sensorOtaLock.restore(!sensorOtaStorageReady || prefs.getBool("sensorotalock", false));
    ota.configure(prefs.getString("otapass", ""));
    Serial.printf("OTA image target: %s\n", ffheater::OtaMaintenance::imageMarker());
    ffheater::Settings saved;
    saved.durationMinutes = prefs.getInt("duration", 60);
    saved.operationMode = static_cast<ffheater::OperationMode>(prefs.getUChar("opmode", 0));
    saved.periodicCycleMinutes = prefs.getUInt("cyclemin", ffheater::DEFAULT_PERIODIC_CYCLE_MINUTES);
    saved.periodicOnMinutes = prefs.getUInt("periodon", ffheater::DEFAULT_PERIODIC_ON_MINUTES);
    saved.sensorFaultPeriodic = prefs.getBool("sensperiod", false);
    saved.onTemperature = prefs.getFloat("ontemp", 10.0);
    saved.offTemperature = prefs.getFloat("offtemp", 15.0);
    saved.ductRise = prefs.getFloat("ductdiff", 4.0f);
    saved.ignitionSeconds = prefs.getUInt("ignsec", ffheater::DEFAULT_IGNITION_SECONDS);
    saved.maxIgnitionAttempts = prefs.getUChar("ignmax", ffheater::DEFAULT_IGNITION_ATTEMPTS);
    saved.cooldownSeconds = prefs.getUInt("coolsec", ffheater::DEFAULT_COOLDOWN_SECONDS);
    saved.startupDownCount = prefs.getUChar("startdown", ffheater::DEFAULT_STARTUP_DOWN_COUNT);
    // v30 changes the default startup correction from ten DOWN pulses to two.
    // Migrate the old default once, while retaining any value chosen after
    // this release through the migration marker.
    if (!prefs.getBool("downv2", false)) {
        saved.startupDownCount = ffheater::DEFAULT_STARTUP_DOWN_COUNT;
        prefs.putUChar("startdown", saved.startupDownCount);
        prefs.putBool("downv2", true);
    }
    if (validSettings(saved)) controller.settings = saved;
    persistedCooldown = prefs.getBool("autooffcool", false);
    if (persistedCooldown) controller.restoreConservativeCooldown(millis());

    nowPrefs.begin("ffnow-sec", false);
    nowKeyReady = ffnow::loadKey(nowPrefs, nowRoot);
    const bool hasSensorMac = nowPrefs.getBytesLength("sensor") == 6 &&
        nowPrefs.getBytes("sensor", sensorMac, 6) == 6 &&
        ffnow::validUnicastMac(sensorMac);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
    Serial.printf("Controller STA MAC=%s, channel=%d\n", WiFi.macAddress().c_str(), WiFi.channel());
    if (nowKeyReady && hasSensorMac && esp_now_init() == ESP_OK) {
        uint8_t pmk[16] = {}, lmk[16] = {};
        const bool derived = ffnow::deriveKeys(nowRoot, pmk, lmk);
        esp_err_t pmkStatus = derived ? esp_now_set_pmk(pmk) : ESP_FAIL;
        esp_now_peer_info_t peer{};
        memcpy(peer.peer_addr, sensorMac, 6);
        peer.channel = 1; peer.ifidx = WIFI_IF_STA; peer.encrypt = true;
        memcpy(peer.lmk, lmk, 16);
        nowPeerReady = pmkStatus == ESP_OK && esp_now_add_peer(&peer) == ESP_OK;
        memset(pmk, 0, sizeof(pmk)); memset(lmk, 0, sizeof(lmk));
        if (nowPeerReady) esp_now_register_recv_cb(OnDataRecv);
    }
    Serial.println(nowPeerReady ? "ESP-NOW v2 encrypted: READY" :
        "ESP-NOW INACTIVE: enter NOW STATUS/INIT/SENSOR via USB serial");

    BLEDevice::init("FF_Heater");
    BLEDevice::setMTU(247);
    pServer = BLEDevice::createServer();
    pServer->setCallbacks(new MyServerCallbacks());
    BLEService* service = pServer->createService(SERVICE_UUID);
    pStatusChar = service->createCharacteristic(CHAR_STATUS_UUID,
        BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
    pStatusChar->addDescriptor(new BLE2902());
    pHistoryChar = service->createCharacteristic(CHAR_HISTORY_UUID, BLECharacteristic::PROPERTY_NOTIFY);
    pHistoryChar->addDescriptor(new BLE2902());
    pSensorConfigChar = service->createCharacteristic(CHAR_SENSOR_CONFIG_UUID,
        BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
    pSensorConfigChar->addDescriptor(new BLE2902());
    pSensorConfigChar->setValue(configMessage.c_str());
    BLECharacteristic* command = service->createCharacteristic(CHAR_CMD_UUID,
        BLECharacteristic::PROPERTY_WRITE);
    command->setCallbacks(new MyCallbacks());
    service->start();
    BLEAdvertising* advertising = BLEDevice::getAdvertising();
    advertising->addServiceUUID(SERVICE_UUID);
    advertising->setScanResponse(true);
    BLEDevice::startAdvertising();
    Serial.println("BLE Ready: 待機中...");
}

void loop() {
    updateButtonPulses();
    handleBLEConnection();
    pollNowSerial();
    if (nowPeerReady) handleRadioPackets();

    const uint32_t now = millis();
    sensorOtaLock.tick(now);
    if (configPending && now - configCreatedAt >= 600000UL) configFail("TIMEOUT");
    ffheater::Command effect = controller.tick(now);
    handleCommands(now, effect);
    mergeEffect(controller.tick(now), effect);
    // Apply once: a same-iteration OFF always wins over ON.
    if (effect == ffheater::Command::OFF) triggerButton(BTN_OFF);
    else if (!ota.active() && !sensorOtaLock.locked() && effect == ffheater::Command::ON) {
        if (triggerButton(BTN_ON)) startupDown.arm(millis(), controller.settings.startupDownCount);
    }
    if (controller.state() == ffheater::HeaterState::OFF) startupDown.cancel();
    const uint32_t downNow = millis();
    if (!ota.active() && !sensorOtaLock.locked() && effect == ffheater::Command::NONE && startupDown.ready(downNow) &&
        !buttons[BTN_ON].high && !buttons[BTN_OFF].high &&
        !buttons[BTN_UP].high && !buttons[BTN_DOWN].high) {
        if (triggerButton(BTN_DOWN)) startupDown.sent(downNow);
    }

    const bool cooldown = controller.cooldownActive(now);
    if (cooldown != persistedCooldown) {
        prefs.putBool("autooffcool", cooldown);
        persistedCooldown = cooldown;
    }
    updateLedPattern();
    sampleHistory(now);
    handleBLENotify(now);
    sendHistory(now);
    ota.service(now, outputsIdle());
    delay(1);
}
