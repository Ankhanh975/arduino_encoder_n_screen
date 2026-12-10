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
    this->enabled = enabled;
  }

  void setValue(int value) {
    this->value = constrain(value, 0, 100);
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

    const uint16_t targetThrottle = enabled
      ? map(value, 0, 100, minThrottle, maxThrottle)
      : 0;
    const uint32_t targetThrottleQ16 =
      static_cast<uint32_t>(targetThrottle) * Q16_ONE;
    const uint32_t now = micros();
    const uint32_t elapsed = now - lastRampUpdateMicros;

    if (elapsed < RAMP_UPDATE_INTERVAL_US) {
      return true;
    }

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
    uint32_t stepsToTarget =
      (remaining + rampStepQ16 - 1) / rampStepQ16;
    const uint32_t steps = min(elapsedSteps, stepsToTarget);
    const uint32_t movement = rampStepQ16 * steps;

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

    const uint16_t nextThrottleCommand =
      currentThrottleQ16 < dshotMinValidThrottleQ16
        ? 0
        : currentThrottleQ16 / Q16_ONE;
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

  BiDirectionalDShot esc;
  int escPin;
  uint16_t minThrottle;
  uint16_t maxThrottle;
  uint32_t rampStepQ16;
  uint8_t rampRate = DEFAULT_RAMP_RATE;
  uint32_t dshotMinValidThrottleQ16;
  StartupState startupState = StartupState::Idle;
  unsigned long startupStateStartedAt = 0;
  int value = 22;
  uint32_t currentThrottleQ16 = 0;
  uint16_t currentThrottleCommand = 0;
  uint32_t lastRampUpdateMicros = 0;
  bool enabled = false;
};

#endif