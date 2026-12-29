#ifndef ESC_CONTROLLER_H
#define ESC_CONTROLLER_H

#include <Arduino.h>
#include "BiDirectionalDShot/src/BiDirectionalDShot.h"

class EscController {
public:
  EscController(
    int pin,
    uint16_t minThrottle,
    uint16_t maxThrottle
  )
    : esc(
        pin,
        true,
        BiDirectionalDShot::Rate::Hz500,
        true
      ),
      escPin(pin),
      minThrottle(minThrottle),
      maxThrottle(maxThrottle),
      rampStepQ16(
        (static_cast<uint32_t>(maxThrottle) * Q16_ONE +
         RAMP_STEPS_FULL_SCALE / 2) /
        RAMP_STEPS_FULL_SCALE
      ),
      dshotMinValidThrottleQ16(
        static_cast<uint32_t>(minThrottle) * Q16_ONE
      ) {}

  bool begin() {
    if (!esc.begin() || !esc.setThrottle(0)) {
      return false;
    }

    startupState = StartupState::WaitingToEnableTelemetry;
    startupStateStartedAt = millis();
    return true;
  }

  void resumeCommunication() {
    digitalWrite(escPin, LOW);
    pinMode(escPin, INPUT);
    startupState = StartupState::WaitingToReconnect;
    startupStateStartedAt = millis();
  }

  void stopCommunication() {
    esc.end();
    startupState = StartupState::Idle;
  }

  void setEnabled(bool enabled) {
    if (enabled && !this->enabled) {
      throttlePhaseMs = 0;
      lastPhaseUpdateMs = millis();
    }
    this->enabled = enabled;
  }

  void setThrottlePeriodMs(unsigned long periodMs) {
    if (periodMs == throttlePeriodMs) {
      return;
    }
    throttlePeriodMs = periodMs;
    throttlePhaseMs = 0;
    lastPhaseUpdateMs = millis();
  }

  bool stopImmediately() {
    enabled = false;
    if (startupState != StartupState::Idle &&
        startupState != StartupState::WaitingToReconnect &&
        !esc.setThrottle(0, true)) {
      return false;
    }

    currentThrottleQ16 = 0;
    currentThrottleCommand = 0;
    lastRampUpdateMicros = micros();
    return true;
  }

  void setValue(int value) {
    this->value = constrain(value, 0, 100);
  }

  void setElectricalRpm(uint32_t electricalRpm) {
    this->electricalRpm = electricalRpm;
  }

  void setRampRate(uint8_t rampRate) {
    this->rampRate = constrain(
      rampRate,
      MIN_RAMP_RATE,
      MAX_RAMP_RATE
    );
    rampStepQ16 = (
      static_cast<uint32_t>(maxThrottle) *
        Q16_ONE *
        this->rampRate +
      RAMP_STEPS_FULL_SCALE * DEFAULT_RAMP_RATE / 2
    ) / (RAMP_STEPS_FULL_SCALE * DEFAULT_RAMP_RATE);
  }

  bool update() {
    if (startupState == StartupState::Idle) {
      return true;
    }

    const unsigned long armingNow = millis();
    if (startupState == StartupState::WaitingToReconnect) {
      if (armingNow - startupStateStartedAt < ESC_RECONNECT_DELAY_MS) {
        return true;
      }

      if (!esc.begin() || !esc.setThrottle(0)) {
        esc.end();
        return false;
      }

      startupState = StartupState::WaitingToEnableTelemetry;
      startupStateStartedAt = armingNow;
      currentThrottleQ16 = 0;
      currentThrottleCommand = 0;
      lastRampUpdateMicros = micros();
      return true;
    }

    if (startupState == StartupState::WaitingToEnableTelemetry) {
      if (armingNow - startupStateStartedAt < ARMING_DELAY_MS) {
        return true;
      }

      if (!esc.sendCommand(13, true)) {
        return false;
      }
      startupState = StartupState::WaitingForTelemetryCommand;
      startupStateStartedAt = armingNow;
      return true;
    }

    if (startupState == StartupState::WaitingForTelemetryCommand) {
      if (armingNow - startupStateStartedAt < TELEMETRY_COMMAND_DURATION_MS) {
        return true;
      }

      if (!esc.setThrottle(0, true)) {
        return false;
      }

      currentThrottleQ16 = 0;
      currentThrottleCommand = 0;
      lastRampUpdateMicros = micros();
      startupState = StartupState::Ready;
      return true;
    }

    if (startupState != StartupState::Ready) {
      return false;
    }

    long modulation = 0;
    if (enabled && throttlePeriodMs != 0) {
      const unsigned long phaseNow = millis();
      const unsigned long phaseElapsed = phaseNow - lastPhaseUpdateMs;
      lastPhaseUpdateMs = phaseNow;
      if (phaseElapsed != 0) {
        const unsigned long nextPhase = throttlePhaseMs + phaseElapsed % throttlePeriodMs;
        throttlePhaseMs = nextPhase >= throttlePeriodMs
          ? nextPhase - throttlePeriodMs : nextPhase;
      }
      const uint16_t phase = throttlePhaseMs * 1024UL / throttlePeriodMs;
      const long scaled = static_cast<long>(maxThrottle - minThrottle) * triangleAt(phase);
      const long divisor = 400L * 1024L;
      modulation = scaled >= 0
        ? (scaled + divisor / 2) / divisor
        : (scaled - divisor / 2) / divisor;
    } else {
      throttlePhaseMs = 0;
      lastPhaseUpdateMs = millis();
    }
    const uint16_t targetThrottle = enabled
      ? map(value, 0, 100, minThrottle, maxThrottle)
      : 0;
    const uint32_t targetThrottleQ16 =
      static_cast<uint32_t>(targetThrottle) * Q16_ONE;
    const uint32_t now = micros();
    const uint32_t elapsed = now - lastRampUpdateMicros;

    if (elapsed >= RAMP_UPDATE_INTERVAL_US) {
      const uint32_t elapsedSteps = elapsed / RAMP_UPDATE_INTERVAL_US;
      lastRampUpdateMicros += elapsedSteps * RAMP_UPDATE_INTERVAL_US;

      if (enabled &&
          currentThrottleQ16 < dshotMinValidThrottleQ16) {
        currentThrottleQ16 = dshotMinValidThrottleQ16;
        if (!esc.setThrottle(minThrottle, true)) {
          return false;
        }

        currentThrottleCommand = minThrottle;
        return true;
      }

      const uint32_t remaining = currentThrottleQ16 > targetThrottleQ16
        ? currentThrottleQ16 - targetThrottleQ16
        : targetThrottleQ16 - currentThrottleQ16;
      const uint16_t currentThrottleValue =
        currentThrottleQ16 / Q16_ONE;
      const int currentValue =
        currentThrottleValue <= minThrottle ||
          maxThrottle <= minThrottle
            ? 0
            : map(
                currentThrottleValue,
                minThrottle,
                maxThrottle,
                0,
                100
              );
      const int targetValue = enabled ? value : 0;
      const int valueDistance = abs(targetValue - currentValue);
      uint32_t effectiveRampStepQ16 = rampStepQ16;
      if (electricalRpm >= MIN_ADAPTIVE_RAMP_ELECTRICAL_RPM) {
        if (valueDistance >= 8) {
          effectiveRampStepQ16 *= 2;
        } else if (valueDistance <= 3) {
          effectiveRampStepQ16 /= 2;
          if (effectiveRampStepQ16 == 0) {
            effectiveRampStepQ16 = 1;
          }
        }
      }

      uint32_t stepsToTarget =
        (remaining + effectiveRampStepQ16 - 1) / effectiveRampStepQ16;
      const uint32_t steps = min(elapsedSteps, stepsToTarget);
      const uint32_t movement = effectiveRampStepQ16 * steps;

      if (currentThrottleQ16 < targetThrottleQ16) {
        currentThrottleQ16 =
          movement >= remaining
            ? targetThrottleQ16
            : currentThrottleQ16 + movement;
      } else if (currentThrottleQ16 > targetThrottleQ16) {
        currentThrottleQ16 =
          movement >= remaining
            ? targetThrottleQ16
            : currentThrottleQ16 - movement;
      }
    }

    uint16_t nextThrottleCommand =
      currentThrottleQ16 < dshotMinValidThrottleQ16
        ? 0
        : currentThrottleQ16 / Q16_ONE;
    if (enabled && modulation != 0 && nextThrottleCommand >= minThrottle) {
      const long adjustedCommand = static_cast<long>(nextThrottleCommand) + modulation;
      nextThrottleCommand = constrain(adjustedCommand,
        static_cast<long>(minThrottle), static_cast<long>(maxThrottle));
    }
    if (nextThrottleCommand == currentThrottleCommand) {
      return true;
    }

    if (!esc.setThrottle(nextThrottleCommand, true)) {
      return false;
    }

    currentThrottleCommand = nextThrottleCommand;
    return true;
  }

  bool readTelemetry(BiDirectionalDShot::Telemetry &telemetry) {
    if (startupState != StartupState::Ready) {
      return false;
    }
    return esc.readTelemetry(telemetry);
  }

private:
  // One cycle is 1024 phase units, with immediate reversals at the peaks.
  static int16_t triangleAt(uint16_t phase) {
    const int16_t position = static_cast<int16_t>(phase);
    if (position < 256) return 4 * position;
    if (position < 768) return 2048 - 4 * position;
    return 4 * position - 4096;
  }

  enum class StartupState : uint8_t {
    Idle,
    WaitingToReconnect,
    WaitingToEnableTelemetry,
    WaitingForTelemetryCommand,
    Ready
  };

  static const uint32_t Q16_ONE = 65536UL;
  static const uint8_t MIN_RAMP_RATE = 1;
  static const uint8_t MAX_RAMP_RATE = 10;
  static const uint8_t DEFAULT_RAMP_RATE = 5;
  static const unsigned long ESC_RECONNECT_DELAY_MS = 2000;
  static const unsigned long ARMING_DELAY_MS = 1500;
  static const unsigned long TELEMETRY_COMMAND_DURATION_MS = 24;
  static const uint32_t RAMP_UPDATE_INTERVAL_US = 16667UL;
  static const uint32_t RAMP_STEPS_FULL_SCALE = 7UL * 60UL / 3UL;
  static const uint32_t ELECTRICAL_RPM_PER_MECHANICAL_RPM = 3UL;
  static const uint32_t MIN_ADAPTIVE_RAMP_ELECTRICAL_RPM =
    7000UL * ELECTRICAL_RPM_PER_MECHANICAL_RPM;

  BiDirectionalDShot esc;
  int escPin;
  uint16_t minThrottle;
  uint16_t maxThrottle;
  uint32_t rampStepQ16;
  uint8_t rampRate = DEFAULT_RAMP_RATE;
  uint32_t dshotMinValidThrottleQ16;
  StartupState startupState = StartupState::Idle;
  unsigned long startupStateStartedAt = 0;
  unsigned long throttlePeriodMs = 2000;
  unsigned long throttlePhaseMs = 0;
  unsigned long lastPhaseUpdateMs = 0;
  int value = 22;
  uint32_t currentThrottleQ16 = 0;
  uint16_t currentThrottleCommand = 0;
  uint32_t electricalRpm = 0;
  uint32_t lastRampUpdateMicros = 0;
  bool enabled = false;
};

#endif
