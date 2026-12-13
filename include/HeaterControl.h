#pragma once

#include <cmath>
#include <cstdint>

namespace ffheater {

constexpr uint8_t FIRMWARE_VERSION = 31;
// Field 20 is consumed by deployed HTML v31. Keep it within the known
// compatibility range and append the actual firmware version to new R frames.
constexpr uint8_t STATUS_COMPAT_VERSION = 28;
// Field 42 is consumed by deployed HTML v32. Keep it at the previous release
// while field 43 carries the actual firmware version for HTML v33 and later.
constexpr uint8_t STATUS_COMPAT_FIRMWARE_VERSION = 29;
constexpr uint32_t COMM_TIMEOUT_MS = 150000UL;
constexpr uint32_t COOLDOWN_MS = 600000UL;
constexpr uint32_t DEFAULT_COOLDOWN_SECONDS = 600;
constexpr uint32_t MIN_COOLDOWN_SECONDS = 0;
constexpr uint32_t MAX_COOLDOWN_SECONDS = 3600;
constexpr uint32_t ROOM_FALLBACK_MS = 1800000UL;
constexpr uint32_t DEFAULT_IGNITION_SECONDS = 300;
constexpr uint8_t DEFAULT_IGNITION_ATTEMPTS = 3;
constexpr uint32_t MAX_IGNITION_SECONDS = 1800;
constexpr uint8_t IGNITION_ATTEMPTS_LIMIT = 5;
constexpr uint32_t MIN_PERIODIC_CYCLE_MINUTES = 25;
constexpr uint32_t MAX_PERIODIC_CYCLE_MINUTES = 180;
constexpr uint32_t PERIODIC_STEP_MINUTES = 5;
constexpr uint32_t MIN_PERIODIC_ON_MINUTES = 15;
constexpr uint32_t MIN_PERIODIC_OFF_MINUTES = 10;
constexpr uint32_t DEFAULT_PERIODIC_CYCLE_MINUTES = 30;
constexpr uint32_t DEFAULT_PERIODIC_ON_MINUTES = 15;
constexpr uint8_t DEFAULT_STARTUP_DOWN_COUNT = 2;
constexpr uint32_t MAX_AUTO_START_DELAY_MINUTES = 60;

enum class HeaterState : uint8_t { OFF, IGNITING, ON, UNCONFIRMED, PERIODIC_ON };
enum class Command : uint8_t { NONE, ON, OFF };
enum class OperationMode : uint8_t { TEMPERATURE, PERIODIC };
enum class ControlMode : uint8_t { NORMAL, ROOM_FALLBACK, DUCT_UNCONFIRMED, SENSOR_STOP, PERIODIC };
enum class StopReason : uint8_t {
    NONE, USER, TIMER, BOTH_SENSORS, COMM_TIMEOUT, IGNITION_FAILED, ROOM_LIMIT, TEMPERATURE
};

struct Settings {
    uint32_t durationMinutes = 60;
    OperationMode operationMode = OperationMode::TEMPERATURE;
    uint32_t periodicCycleMinutes = DEFAULT_PERIODIC_CYCLE_MINUTES;
    uint32_t periodicOnMinutes = DEFAULT_PERIODIC_ON_MINUTES;
    bool sensorFaultPeriodic = false;
    float onTemperature = 10.0f;
    float offTemperature = 15.0f;
    float ductRise = 4.0f; // Current room-to-duct difference; rise from baseline only in room fallback.
    uint32_t ignitionSeconds = DEFAULT_IGNITION_SECONDS;
    uint8_t maxIgnitionAttempts = DEFAULT_IGNITION_ATTEMPTS;
    uint32_t cooldownSeconds = DEFAULT_COOLDOWN_SECONDS;
    uint8_t startupDownCount = DEFAULT_STARTUP_DOWN_COUNT;
};

inline bool validPeriodicSettings(const Settings& settings) {
    return (settings.operationMode == OperationMode::TEMPERATURE ||
            settings.operationMode == OperationMode::PERIODIC) &&
        settings.periodicCycleMinutes >= MIN_PERIODIC_CYCLE_MINUTES &&
        settings.periodicCycleMinutes <= MAX_PERIODIC_CYCLE_MINUTES &&
        settings.periodicCycleMinutes % PERIODIC_STEP_MINUTES == 0 &&
        settings.periodicOnMinutes >= MIN_PERIODIC_ON_MINUTES &&
        settings.periodicOnMinutes % PERIODIC_STEP_MINUTES == 0 &&
        settings.periodicCycleMinutes >= MIN_PERIODIC_OFF_MINUTES &&
        settings.periodicOnMinutes <= settings.periodicCycleMinutes - MIN_PERIODIC_OFF_MINUTES;
}

// Nonblocking startup DOWN sequence, using the same wrap-safe clock as control.
class StartupDownSequence {
public:
    void arm(uint32_t now, uint8_t count) {
        remaining_ = count;
        lastAt_ = now;
        delayMs_ = 1000;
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
    uint32_t lastAt_ = 0, delayMs_ = 1000;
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

    bool scheduleAuto(uint32_t now, uint32_t delayMinutes) {
        if (delayMinutes > MAX_AUTO_START_DELAY_MINUTES || active_ || autoStartPending_) return false;
        if (delayMinutes == 0) {
            startAuto(now);
            return true;
        }
        autoStartPending_ = true;
        autoStartAt_ = now;
        autoStartDelayMs_ = delayMinutes * 60000UL;
        stopReason_ = StopReason::NONE;
        return true;
    }

    void startAuto(uint32_t now) {
        autoStartPending_ = false;
        autoStartDelayMs_ = 0;
        const bool wasActive = active_;
        if (!wasActive) {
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
            activeMode_ = settings.operationMode;
            periodicFallback_ = false;
            periodicInitialWait_ = activeMode_ == OperationMode::PERIODIC;
            periodicCycleMinutes_ = settings.periodicCycleMinutes;
            periodicOnMinutes_ = settings.periodicOnMinutes;
            periodicOffStartedAt_ = now;
            if (activeMode_ == OperationMode::PERIODIC && state_ == HeaterState::ON) {
                state_ = HeaterState::PERIODIC_ON;
                periodicInitialWait_ = false;
                periodicOnStartedAt_ = onCommandStartedAt_;
            }
        }
        active_ = true;
        autoStartedAt_ = now;
        stopReason_ = StopReason::NONE;
    }

    // Leave the current physical heater state untouched while handing control
    // back to the user. This is deliberately different from stopByUser().
    void releaseAuto() {
        active_ = false;
        autoStartPending_ = false;
        autoStartDelayMs_ = 0;
        pendingCommStop_ = false;
        pendingSensorStop_ = false;
        fallback_ = false;
        periodicFallback_ = false;
        periodicInitialWait_ = false;
        if (state_ == HeaterState::PERIODIC_ON) state_ = HeaterState::ON;
        stopReason_ = StopReason::NONE;
    }

    Command stopByUser(uint32_t now) { return stop(StopReason::USER, now, true); }

    // Reserved for an explicit parent-side safety/alarm input. Safety stops
    // always disable automatic operation and cannot be converted to a cycle.
    Command stopBySafety(StopReason reason, uint32_t now) { return stop(reason, now, true); }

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
        // Keep the saved setting exact. A zero-minute debug setting must not
        // be silently changed back to the historical ten-minute floor.
        restoreCooldown(now);
    }
    void cancelCooldown() {
        cooldown_ = false;
        cooldownDurationMs_ = settings.cooldownSeconds * 1000UL;
    }
    bool canEnterMaintenance(uint32_t now) const {
        // Sensor faults must not prevent maintenance. If both readings are
        // fresh, retain the hot-duct veto. Physical shutdown is mandatory even
        // when readings are missing; this predicate cannot prove it.
        return !active_ && !autoStartPending_ && state_ == HeaterState::OFF && !cooldownActive(now) &&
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
        if (autoStartPending_) {
            if (now - autoStartAt_ < autoStartDelayMs_) return Command::NONE;
            autoStartPending_ = false;
            autoStartDelayMs_ = 0;
            startAuto(now);
        }
        if (!active_) {
            // Manual ON can be confirmed without enabling auto or retrying.
            if (state_ == HeaterState::UNCONFIRMED && roomValid(now) && ductValid(now) &&
                duct.temperature - room.temperature >= settings.ductRise)
                state_ = HeaterState::ON;
            return Command::NONE;
        }

        if (activeMode_ == OperationMode::PERIODIC) return tickPeriodic(now);

        // A configured sensor-fault migration is deliberately limited to an
        // OFF state or a confirmed ON state. An ignition attempt that has not
        // been confirmed must still fail through the normal safety path.
        if (settings.sensorFaultPeriodic && sensorAnomaly(now) &&
            (state_ == HeaterState::OFF || state_ == HeaterState::ON)) {
            migrateToPeriodic(now);
            return tickPeriodic(now);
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
    bool autoStartPending() const { return autoStartPending_; }
    uint32_t autoStartRemainingSeconds(uint32_t now) const {
        if (!autoStartPending_ || autoStartDelayMs_ == 0) return 0;
        const uint32_t elapsed = now - autoStartAt_;
        return elapsed < autoStartDelayMs_ ?
            (autoStartDelayMs_ - elapsed + 999UL) / 1000UL : 0;
    }
    HeaterState state() const { return state_; }
    StopReason stopReason() const { return stopReason_; }
    uint8_t ignitionAttempts() const { return attempts_; }
    OperationMode operationMode(uint32_t) const {
        return active_ ? activeMode_ : settings.operationMode;
    }
    bool periodicFallback() const { return active_ && periodicFallback_; }
    uint32_t periodicCycleMinutes() const {
        return active_ && activeMode_ == OperationMode::PERIODIC ? periodicCycleMinutes_ : settings.periodicCycleMinutes;
    }
    uint32_t periodicOnMinutes() const {
        return active_ && activeMode_ == OperationMode::PERIODIC ? periodicOnMinutes_ : settings.periodicOnMinutes;
    }
    uint32_t periodicOffMinutes() const {
        const uint32_t cycle = periodicCycleMinutes();
        const uint32_t on = periodicOnMinutes();
        return cycle >= on ? cycle - on : 0;
    }
    bool sensorFaultPeriodicEnabled() const { return settings.sensorFaultPeriodic; }
    bool communicationValid(uint32_t now) const {
        return hasPacket_ && now - lastPacketAt_ < COMM_TIMEOUT_MS;
    }
    uint32_t dataAgeSeconds(uint32_t now) const {
        return hasPacket_ ? (now - lastPacketAt_) / 1000UL : COMM_TIMEOUT_MS / 1000UL;
    }
    bool roomValid(uint32_t now) const { return communicationValid(now) && room.healthy; }
    bool ductValid(uint32_t now) const { return communicationValid(now) && duct.healthy; }
    ControlMode mode(uint32_t now) const {
        if (operationMode(now) == OperationMode::PERIODIC) return ControlMode::PERIODIC;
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
    int32_t periodicSwitchRemainingSeconds(uint32_t now) const {
        if (!active_ || activeMode_ != OperationMode::PERIODIC) return -1;
        uint32_t remaining = 0;
        if (state_ == HeaterState::PERIODIC_ON) {
            const uint32_t elapsed = now - periodicOnStartedAt_;
            const uint32_t duration = periodicOnMinutes_ * 60000UL;
            remaining = elapsed < duration ? duration - elapsed : 0;
        } else if (periodicInitialWait_) {
            remaining = cooldownActive(now) ? cooldownDurationMs_ - (now - cooldownStartedAt_) : 0;
        } else {
            const uint32_t elapsed = now - periodicOffStartedAt_;
            const uint32_t duration = periodicCycleMinutes_ >= periodicOnMinutes_ ?
                (periodicCycleMinutes_ - periodicOnMinutes_) * 60000UL : 0;
            remaining = elapsed < duration ? duration - elapsed : 0;
            if (cooldownActive(now)) {
                const uint32_t cooldown = cooldownDurationMs_ - (now - cooldownStartedAt_);
                if (cooldown > remaining) remaining = cooldown;
            }
        }
        const uint32_t timer = autoRemainingSeconds(now) * 1000UL;
        if (timer < remaining) remaining = timer;
        return static_cast<int32_t>((remaining + 999UL) / 1000UL);
    }

private:
    bool active_ = false;
    bool autoStartPending_ = false;
    uint32_t autoStartAt_ = 0;
    uint32_t autoStartDelayMs_ = 0;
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
    bool onCommandIssued_ = false;
    uint32_t onCommandStartedAt_ = 0;
    OperationMode activeMode_ = OperationMode::TEMPERATURE;
    bool periodicFallback_ = false;
    bool periodicInitialWait_ = false;
    uint32_t periodicCycleMinutes_ = DEFAULT_PERIODIC_CYCLE_MINUTES;
    uint32_t periodicOnMinutes_ = DEFAULT_PERIODIC_ON_MINUTES;
    uint32_t periodicOnStartedAt_ = 0;
    uint32_t periodicOffStartedAt_ = 0;

    void beginIgnition(uint32_t now) {
        stopReason_ = StopReason::NONE;
        state_ = HeaterState::IGNITING;
        attempts_ = 1;
        lastAttemptAt_ = now;
        onCommandIssued_ = true;
        onCommandStartedAt_ = now;
        baselineValid_ = ductValid(now);
        baselineTemperature_ = baselineValid_ ? duct.temperature : NAN;
        baselineStartedAt_ = now;
        fallback_ = !roomValid(now) && ductValid(now);
        fallbackStartedAt_ = now;
    }

    bool sensorAnomaly(uint32_t now) const {
        return !communicationValid(now) || !roomValid(now) || !ductValid(now);
    }

    void migrateToPeriodic(uint32_t now) {
        activeMode_ = OperationMode::PERIODIC;
        periodicFallback_ = true;
        periodicCycleMinutes_ = settings.periodicCycleMinutes;
        periodicOnMinutes_ = settings.periodicOnMinutes;
        if (state_ == HeaterState::ON) {
            state_ = HeaterState::PERIODIC_ON;
            periodicInitialWait_ = false;
            periodicOnStartedAt_ = onCommandIssued_ ? onCommandStartedAt_ : now;
        } else {
            state_ = HeaterState::OFF;
            periodicInitialWait_ = true;
            periodicOffStartedAt_ = now;
        }
        pendingCommStop_ = false;
        pendingSensorStop_ = false;
        fallback_ = false;
        baselineValid_ = false;
    }

    Command beginPeriodicOn(uint32_t now) {
        // Settings changed during the previous cycle take effect here, never
        // halfway through the current ON or OFF interval.
        periodicCycleMinutes_ = settings.periodicCycleMinutes;
        periodicOnMinutes_ = settings.periodicOnMinutes;
        periodicInitialWait_ = false;
        periodicOnStartedAt_ = now;
        onCommandIssued_ = true;
        onCommandStartedAt_ = now;
        state_ = HeaterState::PERIODIC_ON;
        stopReason_ = StopReason::NONE;
        return Command::ON;
    }

    Command tickPeriodic(uint32_t now) {
        if (now - autoStartedAt_ >= settings.durationMinutes * 60000UL)
            return stop(StopReason::TIMER, now, true);

        if (state_ == HeaterState::PERIODIC_ON) {
            const uint32_t elapsed = now - periodicOnStartedAt_;
            if (elapsed >= periodicOnMinutes_ * 60000UL) {
                state_ = HeaterState::OFF;
                periodicOffStartedAt_ = now;
                restoreCooldown(now);
                return Command::OFF;
            }
            return Command::NONE;
        }

        // A non-periodic state must never be hidden by periodic scheduling;
        // this is a defensive stop for an impossible mixed state.
        if (state_ != HeaterState::OFF)
            return stop(StopReason::IGNITION_FAILED, now, true);

        if (periodicInitialWait_) {
            if (cooldownActive(now)) return Command::NONE;
            return beginPeriodicOn(now);
        }

        const uint32_t offDuration = periodicCycleMinutes_ >= periodicOnMinutes_ ?
            (periodicCycleMinutes_ - periodicOnMinutes_) * 60000UL : 0;
        if (now - periodicOffStartedAt_ < offDuration || cooldownActive(now)) return Command::NONE;
        return beginPeriodicOn(now);
    }

    Command stop(StopReason reason, uint32_t now, bool disableAuto) {
        state_ = HeaterState::OFF;
        autoStartPending_ = false;
        autoStartDelayMs_ = 0;
        if (disableAuto) {
            active_ = false;
            pendingCommStop_ = false;
            pendingSensorStop_ = false;
        }
        stopReason_ = reason;
        fallback_ = false;
        baselineValid_ = false;
        periodicFallback_ = false;
        periodicInitialWait_ = false;
        restoreCooldown(now);
        return Command::OFF;
    }
};

} // namespace ffheater
