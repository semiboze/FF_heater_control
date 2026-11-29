#pragma once

#include <cmath>
#include <cstdint>

namespace ffheater {

constexpr uint32_t COMM_TIMEOUT_MS = 150000UL;
constexpr uint32_t COOLDOWN_MS = 600000UL;
constexpr uint32_t DEFAULT_COOLDOWN_SECONDS = 600;
constexpr uint32_t MIN_COOLDOWN_SECONDS = 60;
constexpr uint32_t MAX_COOLDOWN_SECONDS = 3600;
constexpr uint32_t ROOM_FALLBACK_MS = 1800000UL;
constexpr uint32_t DEFAULT_IGNITION_SECONDS = 300;
constexpr uint8_t DEFAULT_IGNITION_ATTEMPTS = 3;
constexpr uint32_t MAX_IGNITION_SECONDS = 1800;
constexpr uint8_t IGNITION_ATTEMPTS_LIMIT = 5;

enum class HeaterState : uint8_t { OFF, IGNITING, ON, UNCONFIRMED };
enum class Command : uint8_t { NONE, ON, OFF };
enum class ControlMode : uint8_t { NORMAL, ROOM_FALLBACK, DUCT_UNCONFIRMED, SENSOR_STOP };
enum class StopReason : uint8_t {
    NONE, USER, TIMER, BOTH_SENSORS, COMM_TIMEOUT, IGNITION_FAILED, ROOM_LIMIT, TEMPERATURE
};

struct Settings {
    uint32_t durationMinutes = 60;
    float onTemperature = 10.0f;
    float offTemperature = 15.0f;
    float ductRise = 4.0f; // Current room-to-duct difference; rise from baseline only in room fallback.
    uint32_t ignitionSeconds = DEFAULT_IGNITION_SECONDS;
    uint8_t maxIgnitionAttempts = DEFAULT_IGNITION_ATTEMPTS;
    uint32_t cooldownSeconds = DEFAULT_COOLDOWN_SECONDS;
    uint8_t startupDownCount = 10;
};

// Nonblocking startup DOWN sequence, using the same wrap-safe clock as control.
class StartupDownSequence {
public:
    void arm(uint32_t now, uint8_t count) {
        remaining_ = count;
        lastAt_ = now;
        delayMs_ = 2000;
    }
    void cancel() { remaining_ = 0; }
    bool ready(uint32_t now) const { return remaining_ > 0 && now - lastAt_ >= delayMs_; }
    void sent(uint32_t now) {
        if (!ready(now)) return;
        --remaining_;
        lastAt_ = now;
        delayMs_ = 1000;
    }
    uint8_t remaining() const { return remaining_; }
private:
    uint8_t remaining_ = 0;
    uint32_t lastAt_ = 0, delayMs_ = 2000;
};

// A failed measurement takes effect immediately. Recovery needs two new packets,
// not two passes through loop(). NaN must never become a substitute zero reading.
struct SensorHealth {
    float temperature = NAN;
    uint32_t lastValidAt = 0;
    uint8_t normalCount = 0;
    bool healthy = false;

    void receive(float value, uint32_t now) {
        if (!std::isfinite(value)) {
            temperature = NAN;
            normalCount = 0;
            healthy = false;
            return;
        }
        temperature = value;
        lastValidAt = now;
        if (normalCount < 2) ++normalCount;
        healthy = normalCount >= 2;
    }

    void invalidate() {
        healthy = false;
        normalCount = 0;
        temperature = NAN;
    }
};

// All methods run on the Arduino loop task; radio callbacks only enqueue data.
// The clock is injected so the actual production state machine can be tested.
class Controller {
public:
    Settings settings;
    SensorHealth room;
    SensorHealth duct;

    void receive(float roomTemperature, float ductTemperature, uint32_t now) {
        // A long gap breaks the consecutive-normal recovery sequence, even when
        // the next packet arrives before tick() notices the gap.
        if (hasPacket_ && now - lastPacketAt_ >= COMM_TIMEOUT_MS) {
            if (active_) pendingCommStop_ = true;
            room.invalidate();
            duct.invalidate();
        }
        hasPacket_ = true;
        lastPacketAt_ = now;
        room.receive(roomTemperature, now);
        duct.receive(ductTemperature, now);
        if (active_ && !room.healthy && !duct.healthy) pendingSensorStop_ = true;
    }

    void startAuto(uint32_t now) {
        if (!active_) {
            if (state_ == HeaterState::OFF) attempts_ = 0;
            // Preserve a manual attempt that may still be starting.
            if (state_ == HeaterState::UNCONFIRMED && roomValid(now) && ductValid(now)) {
                if (duct.temperature - room.temperature >= settings.ductRise) state_ = HeaterState::ON;
                else if (now - lastAttemptAt_ >= settings.ignitionSeconds * 1000UL) {
                    state_ = HeaterState::OFF;
                    attempts_ = 0;
                    baselineValid_ = false;
                    fallback_ = false;
                } else state_ = HeaterState::IGNITING;
            }
        }
        active_ = true;
        autoStartedAt_ = now;
        stopReason_ = StopReason::NONE;
    }

    Command stopByUser(uint32_t now) { return stop(StopReason::USER, now, true); }

    void recordManualOn(uint32_t now) {
        beginIgnition(now);
        if (!active_) state_ = HeaterState::UNCONFIRMED;
        cooldown_ = false;
        stopReason_ = StopReason::NONE;
    }

    void restoreCooldown(uint32_t now) {
        cooldown_ = true;
        cooldownStartedAt_ = now;
        cooldownDurationMs_ = settings.cooldownSeconds * 1000UL;
    }
    void restoreConservativeCooldown(uint32_t now) {
        restoreCooldown(now);
        if (cooldownDurationMs_ < COOLDOWN_MS) cooldownDurationMs_ = COOLDOWN_MS;
    }
    bool canEnterMaintenance(uint32_t now) const {
        // Sensor faults must not prevent maintenance. If both readings are
        // fresh, retain the hot-duct veto. Physical shutdown is mandatory even
        // when readings are missing; this predicate cannot prove it.
        return !active_ && state_ == HeaterState::OFF && !cooldownActive(now) &&
            (!roomValid(now) || !ductValid(now) || duct.temperature - room.temperature < 4.0f);
    }
    bool canReleaseCooldown(uint32_t now) const {
        return !active_ && state_ == HeaterState::OFF && cooldownActive(now) &&
            roomValid(now) && ductValid(now) &&
            duct.temperature - room.temperature < settings.ductRise;
    }
    bool releaseCooldown(uint32_t now) {
        if (!canReleaseCooldown(now)) return false;
        cooldown_ = false; // Never starts the heater or auto mode.
        return true;
    }
    int32_t ignitionRemainingSeconds(uint32_t now) const {
        if (!active_ || (state_ != HeaterState::IGNITING && state_ != HeaterState::UNCONFIRMED)) return -1;
        if (attempts_ >= settings.maxIgnitionAttempts && !ductValid(now)) return -1;
        const uint32_t interval = settings.ignitionSeconds * 1000UL;
        const uint32_t elapsed = now - lastAttemptAt_;
        uint32_t remain = elapsed < interval ? interval - elapsed : 0;
        if (attempts_ >= settings.maxIgnitionAttempts && !roomValid(now) && baselineValid_) {
            const uint32_t observation = now - baselineStartedAt_;
            if (observation < interval && interval - observation > remain) remain = interval - observation;
        }
        return static_cast<int32_t>((remain + 999UL) / 1000UL);
    }

    Command tick(uint32_t now) {
        if (cooldown_ && !cooldownActive(now)) cooldown_ = false;
        if (!active_) {
            // Manual ON can be confirmed without enabling auto or retrying.
            if (state_ == HeaterState::UNCONFIRMED && roomValid(now) && ductValid(now) &&
                duct.temperature - room.temperature >= settings.ductRise)
                state_ = HeaterState::ON;
            return Command::NONE;
        }

        // Stop decisions always precede ignition and retries, including while
        // OFF or waiting for confirmation. An OFF command is not proof of stop.
        if (pendingCommStop_ || !communicationValid(now)) {
            pendingCommStop_ = false;
            room.invalidate();
            duct.invalidate();
            return stop(StopReason::COMM_TIMEOUT, now, true);
        }
        if (pendingSensorStop_ || (!room.healthy && !duct.healthy))
            return stop(StopReason::BOTH_SENSORS, now, true);
        if (now - autoStartedAt_ >= settings.durationMinutes * 60000UL)
            return stop(StopReason::TIMER, now, true);

        if (state_ != HeaterState::OFF) {
            if (room.healthy && room.temperature >= settings.offTemperature)
                return stop(StopReason::TEMPERATURE, now, false);

            if (room.healthy) {
                fallback_ = false;
            } else if (!fallback_) {
                fallback_ = true;
                fallbackStartedAt_ = now;
            }
            if (fallback_ && now - fallbackStartedAt_ >= ROOM_FALLBACK_MS)
                return stop(StopReason::ROOM_LIMIT, now, false);

            if (state_ == HeaterState::ON) return Command::NONE;

            if (duct.healthy) {
                if (!baselineValid_) {
                    // No valid duct temperature existed at ignition. Start a
                    // fresh observation after recovery, never compare with 0.
                    baselineValid_ = true;
                    baselineTemperature_ = duct.temperature;
                    baselineStartedAt_ = now;
                }
                // Normal operation compares simultaneous room and duct values.
                // Preserve the prior baseline-rise method only for room sensor fallback.
                if ((room.healthy && duct.temperature - room.temperature >= settings.ductRise) ||
                    (!room.healthy && baselineValid_ && duct.temperature - baselineTemperature_ >= settings.ductRise)) {
                    state_ = HeaterState::ON;
                    return Command::NONE;
                }
            }

            if (now - lastAttemptAt_ >= (settings.ignitionSeconds * 1000UL)) {
                if (attempts_ < settings.maxIgnitionAttempts) {
                    ++attempts_;
                    lastAttemptAt_ = now;
                    if (attempts_ == settings.maxIgnitionAttempts && !duct.healthy)
                        state_ = HeaterState::UNCONFIRMED;
                    return Command::ON;
                }
                if (duct.healthy) {
                    if (room.healthy || now - baselineStartedAt_ >= (settings.ignitionSeconds * 1000UL))
                        return stop(StopReason::IGNITION_FAILED, now, true);
                } else {
                    state_ = HeaterState::UNCONFIRMED;
                }
            }
            return Command::NONE;
        }

        if (cooldownActive(now)) return Command::NONE;
        const float controlTemperature = room.healthy ? room.temperature : duct.temperature;
        if (controlTemperature <= settings.onTemperature) {
            beginIgnition(now);
            return Command::ON;
        }
        return Command::NONE;
    }

    bool active() const { return active_; }
    HeaterState state() const { return state_; }
    StopReason stopReason() const { return stopReason_; }
    uint8_t ignitionAttempts() const { return attempts_; }
    bool communicationValid(uint32_t now) const {
        return hasPacket_ && now - lastPacketAt_ < COMM_TIMEOUT_MS;
    }
    uint32_t dataAgeSeconds(uint32_t now) const {
        return hasPacket_ ? (now - lastPacketAt_) / 1000UL : COMM_TIMEOUT_MS / 1000UL;
    }
    bool roomValid(uint32_t now) const { return communicationValid(now) && room.healthy; }
    bool ductValid(uint32_t now) const { return communicationValid(now) && duct.healthy; }
    ControlMode mode(uint32_t now) const {
        if (!roomValid(now) && !ductValid(now)) return ControlMode::SENSOR_STOP;
        if (!roomValid(now)) return ControlMode::ROOM_FALLBACK;
        if (!ductValid(now)) return ControlMode::DUCT_UNCONFIRMED;
        return ControlMode::NORMAL;
    }
    bool cooldownActive(uint32_t now) const {
        return cooldown_ && now - cooldownStartedAt_ < cooldownDurationMs_;
    }
    uint32_t cooldownRemainingSeconds(uint32_t now) const {
        return cooldownActive(now) ? (cooldownDurationMs_ - (now - cooldownStartedAt_) + 999UL) / 1000UL : 0;
    }
    int32_t fallbackRemainingSeconds(uint32_t now) const {
        if (!active_ || !fallback_ || state_ == HeaterState::OFF) return -1;
        const uint32_t elapsed = now - fallbackStartedAt_;
        return elapsed < ROOM_FALLBACK_MS ? (ROOM_FALLBACK_MS - elapsed + 999UL) / 1000UL : 0;
    }
    uint32_t autoRemainingSeconds(uint32_t now) const {
        if (!active_) return 0;
        const uint32_t elapsed = now - autoStartedAt_;
        const uint32_t duration = settings.durationMinutes * 60000UL;
        return elapsed < duration ? (duration - elapsed) / 1000UL : 0;
    }

private:
    bool active_ = false;
    bool hasPacket_ = false;
    bool pendingCommStop_ = false;
    bool pendingSensorStop_ = false;
    uint32_t lastPacketAt_ = 0;
    uint32_t autoStartedAt_ = 0;
    HeaterState state_ = HeaterState::OFF;
    StopReason stopReason_ = StopReason::NONE;
    bool cooldown_ = false;
    uint32_t cooldownStartedAt_ = 0;
    uint32_t cooldownDurationMs_ = COOLDOWN_MS;
    bool fallback_ = false;
    uint32_t fallbackStartedAt_ = 0;
    uint8_t attempts_ = 0;
    uint32_t lastAttemptAt_ = 0;
    bool baselineValid_ = false;
    float baselineTemperature_ = NAN;
    uint32_t baselineStartedAt_ = 0;

    void beginIgnition(uint32_t now) {
        stopReason_ = StopReason::NONE;
        state_ = HeaterState::IGNITING;
        attempts_ = 1;
        lastAttemptAt_ = now;
        baselineValid_ = ductValid(now);
        baselineTemperature_ = baselineValid_ ? duct.temperature : NAN;
        baselineStartedAt_ = now;
        fallback_ = !roomValid(now) && ductValid(now);
        fallbackStartedAt_ = now;
    }

    Command stop(StopReason reason, uint32_t now, bool disableAuto) {
        state_ = HeaterState::OFF;
        if (disableAuto) {
            active_ = false;
            pendingCommStop_ = false;
            pendingSensorStop_ = false;
        }
        stopReason_ = reason;
        fallback_ = false;
        baselineValid_ = false;
        restoreCooldown(now);
        return Command::OFF;
    }
};

} // namespace ffheater
