#include "HeaterControl.h"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using ffheater::Command;
using ffheater::Controller;
using ffheater::HeaterState;
using ffheater::OperationMode;
using ffheater::StopReason;

namespace {

constexpr uint32_t MINUTE = 60000UL;
const float MISSING = std::numeric_limits<float>::quiet_NaN();

#define CHECK(condition) do { \
    if (!(condition)) throw std::runtime_error(std::string(__func__) + ":" + \
        std::to_string(__LINE__) + " " #condition); \
} while (false)

void periodic_runs_without_sensor_packets() {
    Controller controller;
    controller.settings.operationMode = OperationMode::PERIODIC;
    controller.settings.durationMinutes = 70;
    controller.settings.periodicCycleMinutes = 30;
    controller.settings.periodicOnMinutes = 15;

    controller.startAuto(0);
    CHECK(controller.tick(0) == Command::ON);
    CHECK(controller.state() == HeaterState::PERIODIC_ON);
    CHECK(controller.operationMode(0) == OperationMode::PERIODIC);
    CHECK(controller.periodicSwitchRemainingSeconds(5 * MINUTE) == 600);
    CHECK(controller.tick(15 * MINUTE) == Command::OFF);
    CHECK(controller.active());
    CHECK(controller.state() == HeaterState::OFF);
    CHECK(controller.tick(30 * MINUTE - 1) == Command::NONE);
    CHECK(controller.tick(30 * MINUTE) == Command::ON);
    CHECK(controller.state() == HeaterState::PERIODIC_ON);
    CHECK(controller.tick(70 * MINUTE) == Command::OFF);
    CHECK(!controller.active());
    CHECK(controller.stopReason() == StopReason::TIMER);
}

void bounds_and_cooling_wait_are_enforced() {
    ffheater::Settings settings;
    settings.periodicCycleMinutes = 25;
    settings.periodicOnMinutes = 15;
    CHECK(ffheater::validPeriodicSettings(settings));
    settings.periodicCycleMinutes = 27;
    CHECK(!ffheater::validPeriodicSettings(settings));
    settings.periodicCycleMinutes = 25;
    settings.periodicOnMinutes = 10;
    CHECK(!ffheater::validPeriodicSettings(settings));
    settings.periodicOnMinutes = 20;
    CHECK(!ffheater::validPeriodicSettings(settings));
    settings.periodicCycleMinutes = 180;
    settings.periodicOnMinutes = 170;
    CHECK(ffheater::validPeriodicSettings(settings));
    settings.periodicOnMinutes = 175;
    CHECK(!ffheater::validPeriodicSettings(settings));
    settings.periodicOnMinutes = UINT32_MAX;
    CHECK(!ffheater::validPeriodicSettings(settings));

    Controller controller;
    controller.settings.operationMode = OperationMode::PERIODIC;
    controller.settings.durationMinutes = 90;
    controller.settings.periodicCycleMinutes = 25;
    controller.settings.periodicOnMinutes = 15;
    controller.settings.cooldownSeconds = 1200;
    controller.startAuto(0);
    CHECK(controller.tick(0) == Command::ON);
    CHECK(controller.tick(15 * MINUTE) == Command::OFF);
    CHECK(controller.tick(25 * MINUTE) == Command::NONE);
    CHECK(controller.tick(35 * MINUTE - 1) == Command::NONE);
    CHECK(controller.tick(35 * MINUTE) == Command::ON);
}

void manual_stop_does_not_restart_cycle() {
    Controller controller;
    controller.settings.operationMode = OperationMode::PERIODIC;
    controller.startAuto(0);
    CHECK(controller.tick(0) == Command::ON);
    CHECK(controller.stopByUser(1) == Command::OFF);
    CHECK(!controller.active());
    CHECK(controller.tick(60 * MINUTE) == Command::NONE);
    CHECK(controller.stopReason() == StopReason::USER);
}

void auto_release_keeps_current_heater_state() {
    Controller controller;
    controller.settings.operationMode = OperationMode::PERIODIC;
    controller.startAuto(0);
    CHECK(controller.tick(0) == Command::ON);
    controller.releaseAuto();
    CHECK(!controller.active());
    CHECK(controller.state() == HeaterState::ON);
    CHECK(controller.tick(30 * MINUTE) == Command::NONE);

    Controller waiting;
    waiting.settings.operationMode = OperationMode::PERIODIC;
    waiting.startAuto(0);
    waiting.releaseAuto();
    CHECK(!waiting.active());
    CHECK(waiting.state() == HeaterState::OFF);
    CHECK(waiting.tick(30 * MINUTE) == Command::NONE);
}

void delayed_auto_start_is_parent_side_and_cancellable() {
    Controller controller;
    controller.settings.operationMode = OperationMode::PERIODIC;
    controller.settings.durationMinutes = 30;
    CHECK(controller.scheduleAuto(100, 5));
    CHECK(controller.autoStartPending());
    CHECK(controller.autoStartRemainingSeconds(100) == 300);
    CHECK(!controller.canEnterMaintenance(100));
    CHECK(controller.tick(100 + 5 * MINUTE - 1) == Command::NONE);
    CHECK(controller.autoStartPending());
    CHECK(controller.tick(100 + 5 * MINUTE) == Command::ON);
    CHECK(!controller.autoStartPending());
    CHECK(controller.active());
    CHECK(controller.state() == HeaterState::PERIODIC_ON);

    Controller cancelled;
    cancelled.settings.operationMode = OperationMode::PERIODIC;
    CHECK(cancelled.scheduleAuto(0, 10));
    CHECK(cancelled.stopByUser(1) == Command::OFF);
    CHECK(!cancelled.autoStartPending());
    CHECK(cancelled.tick(10 * MINUTE) == Command::NONE);
    CHECK(!cancelled.active());

    Controller invalid;
    CHECK(!invalid.scheduleAuto(0, ffheater::MAX_AUTO_START_DELAY_MINUTES + 1));

    Controller wrapped;
    wrapped.settings.operationMode = OperationMode::PERIODIC;
    const uint32_t start = std::numeric_limits<uint32_t>::max() - 2 * MINUTE;
    CHECK(wrapped.scheduleAuto(start, 5));
    CHECK(wrapped.autoStartRemainingSeconds(static_cast<uint32_t>(start + 2 * MINUTE)) == 180);
    CHECK(wrapped.tick(static_cast<uint32_t>(start + 5 * MINUTE)) == Command::ON);
}

void sensor_failure_migrates_and_keeps_elapsed_on_time() {
    Controller controller;
    controller.settings.sensorFaultPeriodic = true;
    controller.settings.durationMinutes = 60;
    controller.settings.periodicCycleMinutes = 30;
    controller.settings.periodicOnMinutes = 15;
    controller.receive(8, 8, 0);
    controller.receive(8, 8, 1);
    controller.startAuto(2);
    CHECK(controller.tick(2) == Command::ON);
    controller.receive(8, 13, 3);
    CHECK(controller.tick(3) == Command::NONE);
    CHECK(controller.state() == HeaterState::ON);

    controller.receive(MISSING, 13, 5 * MINUTE);
    CHECK(controller.tick(5 * MINUTE) == Command::NONE);
    CHECK(controller.operationMode(5 * MINUTE) == OperationMode::PERIODIC);
    CHECK(controller.periodicFallback());
    CHECK(controller.state() == HeaterState::PERIODIC_ON);
    CHECK(controller.tick(15 * MINUTE) == Command::NONE);
    CHECK(controller.tick(15 * MINUTE + 2) == Command::OFF);

    controller.receive(8, 13, 16 * MINUTE);
    CHECK(controller.tick(16 * MINUTE) == Command::NONE);
    CHECK(controller.active());
    CHECK(controller.periodicFallback());
}

void migration_turns_off_immediately_after_on_limit() {
    Controller controller;
    controller.settings.sensorFaultPeriodic = true;
    controller.settings.periodicOnMinutes = 15;
    controller.receive(8, 8, 0);
    controller.receive(8, 8, 1);
    controller.startAuto(2);
    CHECK(controller.tick(2) == Command::ON);
    controller.receive(8, 13, 3);
    CHECK(controller.tick(3) == Command::NONE);
    controller.receive(MISSING, 13, 16 * MINUTE);
    CHECK(controller.tick(16 * MINUTE) == Command::OFF);
    CHECK(controller.active());
    CHECK(controller.state() == HeaterState::OFF);
}

void disabled_migration_preserves_temperature_safety() {
    Controller controller;
    controller.settings.sensorFaultPeriodic = false;
    controller.receive(8, 8, 0);
    controller.receive(8, 8, 1);
    controller.startAuto(2);
    CHECK(controller.tick(2) == Command::ON);
    controller.receive(8, 13, 3);
    CHECK(controller.tick(3) == Command::NONE);
    controller.receive(MISSING, 13, MINUTE);
    CHECK(controller.tick(MINUTE) == Command::NONE);
    CHECK(controller.operationMode(MINUTE) == OperationMode::TEMPERATURE);
    CHECK(controller.active());
}

void ignition_failure_is_not_hidden_by_migration() {
    Controller controller;
    controller.settings.sensorFaultPeriodic = true;
    controller.settings.ignitionSeconds = 1;
    controller.settings.maxIgnitionAttempts = 1;
    controller.receive(8, 8, 0);
    controller.receive(8, 8, 1);
    controller.startAuto(2);
    CHECK(controller.tick(2) == Command::ON);
    controller.receive(MISSING, 8, 1002);
    CHECK(controller.tick(1002) == Command::OFF);
    CHECK(!controller.active());
    CHECK(controller.stopReason() == StopReason::IGNITION_FAILED ||
          controller.stopReason() == StopReason::BOTH_SENSORS);
    CHECK(controller.operationMode(1002) == OperationMode::TEMPERATURE);
}

void changed_period_applies_on_next_cycle() {
    Controller controller;
    controller.settings.operationMode = OperationMode::PERIODIC;
    controller.settings.durationMinutes = 90;
    controller.settings.periodicCycleMinutes = 30;
    controller.settings.periodicOnMinutes = 15;
    controller.startAuto(0);
    CHECK(controller.tick(0) == Command::ON);
    controller.settings.periodicCycleMinutes = 60;
    controller.settings.periodicOnMinutes = 20;
    CHECK(controller.tick(15 * MINUTE) == Command::OFF);
    CHECK(controller.tick(30 * MINUTE - 1) == Command::NONE);
    CHECK(controller.tick(30 * MINUTE) == Command::ON);
    CHECK(controller.periodicCycleMinutes() == 60);
    CHECK(controller.periodicOnMinutes() == 20);
    CHECK(controller.tick(50 * MINUTE - 1) == Command::NONE);
    CHECK(controller.tick(50 * MINUTE) == Command::OFF);
}

void periodic_deadlines_survive_millis_wrap() {
    const uint32_t start = std::numeric_limits<uint32_t>::max() - 2 * MINUTE;
    Controller controller;
    controller.settings.operationMode = OperationMode::PERIODIC;
    controller.settings.durationMinutes = 60;
    controller.startAuto(start);
    CHECK(controller.tick(start) == Command::ON);
    CHECK(controller.tick(static_cast<uint32_t>(start + 15 * MINUTE)) == Command::OFF);
    CHECK(controller.tick(static_cast<uint32_t>(start + 30 * MINUTE)) == Command::ON);
    CHECK(controller.tick(static_cast<uint32_t>(start + 60 * MINUTE)) == Command::OFF);
}

} // namespace

int main() {
    const struct { const char* name; void (*run)(); } tests[] = {
        {"periodic operation without sensor packets", periodic_runs_without_sensor_packets},
        {"periodic bounds and cooldown priority", bounds_and_cooling_wait_are_enforced},
        {"manual stop does not restart cycle", manual_stop_does_not_restart_cycle},
        {"auto release keeps current heater state", auto_release_keeps_current_heater_state},
        {"delayed auto start is parent-side and cancellable", delayed_auto_start_is_parent_side_and_cancellable},
        {"sensor migration carries elapsed ON time", sensor_failure_migrates_and_keeps_elapsed_on_time},
        {"sensor migration turns off after ON limit", migration_turns_off_immediately_after_on_limit},
        {"disabled migration preserves temperature control", disabled_migration_preserves_temperature_safety},
        {"ignition failure is not hidden by migration", ignition_failure_is_not_hidden_by_migration},
        {"period changes apply on next cycle", changed_period_applies_on_next_cycle},
        {"periodic deadlines survive millis wrap", periodic_deadlines_survive_millis_wrap},
    };
    size_t failed = 0;
    for (const auto& test : tests) {
        try {
            test.run();
            std::cout << "PASS: " << test.name << '\n';
        } catch (const std::exception& error) {
            ++failed;
            std::cerr << "FAIL: " << test.name << ": " << error.what() << '\n';
        }
    }
    std::cout << (sizeof(tests) / sizeof(tests[0])) - failed << "/"
              << sizeof(tests) / sizeof(tests[0]) << " tests passed\n";
    return failed == 0 ? 0 : 1;
}
