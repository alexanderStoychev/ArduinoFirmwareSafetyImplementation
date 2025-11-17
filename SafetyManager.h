#pragma once

#include <Arduino.h>
#include <stdint.h>

class IMUSensor;

/**
 * SafetyManager encapsulates all logic required to determine whether it is safe
 * to drive the oscillators.  At the moment it only supports manual emergency stop
 * requests, however the public API is intentionally designed so that future
 * automatic triggers (IMU rules, communications watchdogs, etc.) can plug in
 * without refactoring the firmware entry points.
 */
class SafetyManager
{
public:
    enum class TriggerSource : uint8_t
    {
        None = 0,
        ManualCommand = 1,
        AutomaticSensor = 2,
        CommunicationWatchdog = 3
    };

    struct SafetyStatus
    {
        bool manualStopActive;
        bool automaticStopActive;
        bool emergencyStopActive;
        TriggerSource lastTriggerSource;
    };

    void init(IMUSensor *imuSensor = nullptr)
    {
        imu = imuSensor;
    }

    /**
     * Placeholder for automatic safety logic.  The method is invoked once per
     * firmware loop so future rules can evaluate sensor data and trigger the
     * emergency stop without changing the loop structure.
     */
    void update()
    {
        evaluateAutomaticSafety();
    }

    bool triggerManualStop()
    {
        if (manualStopActive)
            return false;

        manualStopActive = true;
        lastTriggerSource = TriggerSource::ManualCommand;
        return true;
    }

    bool clearManualStop()
    {
        if (!manualStopActive)
            return false;

        manualStopActive = false;
        resetTriggerIfClear();
        return true;
    }

    bool triggerAutomaticStop(TriggerSource source = TriggerSource::AutomaticSensor)
    {
        if (automaticStopActive)
            return false;

        automaticStopActive = true;
        lastTriggerSource = source;
        return true;
    }

    bool clearAutomaticStop()
    {
        if (!automaticStopActive)
            return false;

        automaticStopActive = false;
        resetTriggerIfClear();
        return true;
    }

    bool isEmergencyStopActive() const
    {
        return manualStopActive || automaticStopActive;
    }

    SafetyStatus getStatus() const
    {
        return SafetyStatus{
            manualStopActive,
            automaticStopActive,
            isEmergencyStopActive(),
            lastTriggerSource};
    }

    void setIMUSensor(IMUSensor *imuSensor)
    {
        imu = imuSensor;
    }

private:
    void evaluateAutomaticSafety()
    {
        if (imu == nullptr)
            return;

        // Future IMU/communications checks will be evaluated here.  They can call
        // triggerAutomaticStop/clearAutomaticStop to change the safety state.
    }

    void resetTriggerIfClear()
    {
        if (!manualStopActive && !automaticStopActive)
            lastTriggerSource = TriggerSource::None;
    }

    IMUSensor *imu = nullptr;
    bool manualStopActive = false;
    bool automaticStopActive = false;
    TriggerSource lastTriggerSource = TriggerSource::None;
};

