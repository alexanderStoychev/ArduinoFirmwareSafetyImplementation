#pragma once

#include <Arduino.h>
#include <stdint.h>

#include "IMUSensor.h"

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

    struct MotionSample
    {
        vec3 linearAcceleration{};
        vec3 gravity{};
        vec3 gyroscope{};
        quarternion rotation{};

        uint8_t accelerationAccuracy = 0;
        uint8_t gravityAccuracy = 0;
        uint8_t gyroAccuracy = 0;
        uint8_t rotationAccuracy = 0;

        uint32_t timestamp = 0;
    };

    static constexpr size_t MOTION_HISTORY_SIZE = 20;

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
        captureIMUSample();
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

    bool hasMotionSample() const
    {
        return motionSampleValid;
    }

    const MotionSample &latestMotionSample() const
    {
        return lastMotionSample;
    }

    size_t motionHistoryLength() const
    {
        return motionHistoryCount;
    }

    bool motionHistorySample(size_t indexFromNewest, MotionSample &outSample) const
    {
        if (indexFromNewest >= motionHistoryCount)
            return false;

        size_t mostRecentIndex = (motionHistoryIndex + MOTION_HISTORY_SIZE - 1) % MOTION_HISTORY_SIZE;
        size_t targetIndex = (mostRecentIndex + MOTION_HISTORY_SIZE - indexFromNewest) % MOTION_HISTORY_SIZE;
        outSample = motionHistory[targetIndex];
        return true;
    }

private:
    void evaluateAutomaticSafety()
    {
        if (imu == nullptr)
            return;

        // Future IMU/communications checks will be evaluated here.  They can call
        // triggerAutomaticStop/clearAutomaticStop to change the safety state.
    }

    void captureIMUSample()
    {
        if (imu == nullptr)
        {
            motionSampleValid = false;
            return;
        }

        auto &rawData = imu->rawData;

        lastMotionSample.linearAcceleration = rawData.accelerometer.value;
        lastMotionSample.gravity = rawData.gravity.value;
        lastMotionSample.gyroscope = rawData.gyroscope.value;
        lastMotionSample.rotation = rawData.rotation.value;

        lastMotionSample.accelerationAccuracy = rawData.accelerometer.accuracy;
        lastMotionSample.gravityAccuracy = rawData.gravity.accuracy;
        lastMotionSample.gyroAccuracy = rawData.gyroscope.accuracy;
        lastMotionSample.rotationAccuracy = rawData.rotation.accuracy;

        lastMotionSample.timestamp = rawData.accelerometer.timestamp;

        motionSampleValid = true;
        pushMotionHistory(lastMotionSample);
    }

    void resetTriggerIfClear()
    {
        if (!manualStopActive && !automaticStopActive)
            lastTriggerSource = TriggerSource::None;
    }

    void pushMotionHistory(const MotionSample &sample)
    {
        motionHistory[motionHistoryIndex] = sample;
        motionHistoryIndex = (motionHistoryIndex + 1) % MOTION_HISTORY_SIZE;
        if (motionHistoryCount < MOTION_HISTORY_SIZE)
            ++motionHistoryCount;
    }

    IMUSensor *imu = nullptr;
    bool manualStopActive = false;
    bool automaticStopActive = false;
    TriggerSource lastTriggerSource = TriggerSource::None;
    MotionSample lastMotionSample{};
    bool motionSampleValid = false;
    MotionSample motionHistory[MOTION_HISTORY_SIZE]{};
    size_t motionHistoryIndex = 0;
    size_t motionHistoryCount = 0;
};

