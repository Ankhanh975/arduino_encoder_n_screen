#include <Wire.h>
#if defined(__AVR_ATmega328P__)
#include <avr/interrupt.h>
#endif
#include "BiDirectionalDShot/src/BiDirectionalDShot.h"
#include "BiDirectionalDShot/src/BiDirectionalDShot.cpp"
#include "ConfigureController.h"
#include "DisplayController.h"
#include "EncoderController.h"

// =========================
// Hardware configuration
// =========================

const int CLK_PIN = 2;
const int DT_PIN  = 4;
const int SW_PIN  = 5;
const int ESC_PIN = 8;
const uint16_t MIN_DSHOT_THROTTLE = 250;
const uint16_t MAX_DSHOT_THROTTLE = 2047;

SSD1306Display display(Wire);
ConfigureController configureController(display);

// =========================
// ESC controller
// =========================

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
      minThrottle(minThrottle),
      maxThrottle(maxThrottle) {}

  bool begin() {
    if (!esc.begin() || !esc.setThrottle(0)) {
      return false;
    }

    startupState = StartupState::WaitingToEnableTelemetry;
    startupStateStartedAt = millis();
    return true;
  }

  void resumeCommunication() {
    digitalWrite(ESC_PIN, LOW);
    pinMode(ESC_PIN, INPUT);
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
        currentThrottleQ16 < DSHOT_MIN_VALID_THROTTLE_Q16) {
      currentThrottleQ16 = DSHOT_MIN_VALID_THROTTLE_Q16;
      if (!esc.setThrottle(MIN_DSHOT_THROTTLE, true)) {
        return false;
      }

      currentThrottleCommand = MIN_DSHOT_THROTTLE;
      return true;
    }

    const uint32_t remaining = currentThrottleQ16 > targetThrottleQ16
      ? currentThrottleQ16 - targetThrottleQ16
      : targetThrottleQ16 - currentThrottleQ16;
    uint32_t stepsToTarget =
      (remaining + RAMP_STEP_Q16 - 1) / RAMP_STEP_Q16;
    const uint32_t steps = min(elapsedSteps, stepsToTarget);
    const uint32_t movement = RAMP_STEP_Q16 * steps;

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
      currentThrottleQ16 < DSHOT_MIN_VALID_THROTTLE_Q16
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

  BiDirectionalDShot esc;
  uint16_t minThrottle;
  uint16_t maxThrottle;
  StartupState startupState = StartupState::Idle;
  unsigned long startupStateStartedAt = 0;
  int value = 22;
  uint32_t currentThrottleQ16 = 0;
  uint16_t currentThrottleCommand = 0;
  uint32_t lastRampUpdateMicros = 0;
  bool enabled = false;

  static const uint32_t Q16_ONE = 65536UL;
  static const unsigned long ESC_RECONNECT_DELAY_MS = 2000;
  static const unsigned long ARMING_DELAY_MS = 1500;
  static const unsigned long TELEMETRY_COMMAND_DURATION_MS = 24;
  static const uint32_t RAMP_UPDATE_INTERVAL_US = 16667UL;
  static const uint32_t RAMP_STEPS_FULL_SCALE = 7UL * 60UL / 3UL;
  static const uint32_t RAMP_STEP_Q16 =
    (static_cast<uint32_t>(MAX_DSHOT_THROTTLE) * Q16_ONE +
     RAMP_STEPS_FULL_SCALE / 2) /
    RAMP_STEPS_FULL_SCALE;
  static const uint32_t DSHOT_MIN_VALID_THROTTLE_Q16 =
    static_cast<uint32_t>(MIN_DSHOT_THROTTLE) * Q16_ONE;
};

// =========================
// Application
// =========================

EncoderController encoder(CLK_PIN, DT_PIN, SW_PIN);
EscController escController(
  ESC_PIN,
  MIN_DSHOT_THROTTLE,
  MAX_DSHOT_THROTTLE
);
DisplayController displayController(
  display,
  Wire,
  configureController
);

#if defined(__AVR_ATmega328P__)
ISR(PCINT2_vect) {
  encoder.handleEncoderInterrupt();
}
#endif

const unsigned long DISPLAY_SLEEP_TIMEOUT = 60000;
const uint32_t DISPLAY_REFRESH_INTERVAL_US = 16667UL;

int value = 22;
bool enabled = false;
bool locked = false;
bool telemetryAvailable = false;
uint8_t temperatureCelsius = 0;
uint16_t currentAmps = 0;
bool currentTelemetryAvailable = false;
uint8_t voltageQuarterVolts = 0;
uint32_t electricalRpm = 0;
unsigned long lastInputTime = 0;
uint32_t lastDisplayRefreshMicros = 0;
bool displayAsleep = false;
bool suppressNextButtonEvent = false;

void stopWithError(const __FlashStringHelper *message) {
  displayController.showError(message);
  while (true) {}
}

void refreshDisplay() {
  displayController.render(
    value,
    enabled,
    telemetryAvailable,
    currentTelemetryAvailable,
    temperatureCelsius,
    currentAmps,
    voltageQuarterVolts,
    electricalRpm,
    locked
  );
}

void registerInput() {
  lastInputTime = millis();
}

void wakeDisplay() {
  if (displayAsleep) {
    displayController.wake();
    displayAsleep = false;
    refreshDisplay();
  }
}

void setup() {
  value = 22;
  enabled = false;
  configureController.begin();

  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(25000, true);

  encoder.begin();
  displayController.begin();

  if (!escController.begin()) {
    stopWithError(F("Failed to start DShot ESC control."));
  }

  refreshDisplay();
  lastDisplayRefreshMicros = micros();
  pinMode(1, INPUT);
  lastInputTime = millis();
}

void loop() {
  BiDirectionalDShot::Telemetry telemetry;
  if (escController.readTelemetry(telemetry) && telemetry.crcValid) {
    telemetryAvailable = true;
    temperatureCelsius = telemetry.temperatureCelsius;
    currentAmps = telemetry.currentAmps;
    currentTelemetryAvailable = telemetry.currentAvailable;
    voltageQuarterVolts = telemetry.voltageQuarterVolts;
    electricalRpm = telemetry.periodMicroseconds > 0
      ? 60000000UL / telemetry.periodMicroseconds
      : 0;
  }

  const EncoderController::ButtonEvent buttonEvent =
    encoder.readButtonEvent();
  const int rotation = encoder.readRotation();
  bool refreshNeeded = false;

  if (configureController.active()) {
    if (rotation != 0) {
      registerInput();
      refreshNeeded = configureController.rotate(rotation);
    }
  } else if (locked && rotation > 0 && encoder.isButtonHeld()) {
    escController.resumeCommunication();
    value += 2;
    value = constrain(value, 0, 100);
    escController.setValue(value);
    locked = false;
    suppressNextButtonEvent = true;
    registerInput();
    refreshNeeded = true;
  } else if (rotation != 0 && enabled && !displayAsleep) {
    registerInput();
    int remainingRotation = rotation;
    while (remainingRotation != 0) {
      const int direction = remainingRotation > 0 ? 1 : -1;
      value += direction * 2;
      value = constrain(value, 0, 100);
      remainingRotation -= direction;
    }
    escController.setValue(value);
    refreshNeeded = true;
  }

  if (buttonEvent != EncoderController::ButtonEvent::None) {
    const bool wasAsleep = displayAsleep;
    registerInput();

    if (wasAsleep) {
      wakeDisplay();
    }

    if (suppressNextButtonEvent) {
      suppressNextButtonEvent = false;
    } else if (configureController.active()) {
      if (buttonEvent == EncoderController::ButtonEvent::ShortClick) {
        configureController.click();
        refreshNeeded = true;
      }
    } else if (locked) {
      refreshNeeded = true;
    } else if (
      buttonEvent == EncoderController::ButtonEvent::DoubleClick &&
      !displayAsleep
    ) {
      enabled = false;
      value = 22;
      escController.setValue(value);
      escController.setEnabled(false);
      configureController.enter();
      registerInput();
      refreshNeeded = true;
    } else if (buttonEvent == EncoderController::ButtonEvent::LongClick) {
      locked = true;
      enabled = false;
      value = 22;
      escController.setValue(value);
      escController.setEnabled(false);
      escController.stopCommunication();
    } else if (buttonEvent == EncoderController::ButtonEvent::ShortClick) {
      enabled = !enabled;
      if (!enabled) {
        value = 22;
        escController.setValue(value);
      }
      escController.setEnabled(enabled);
    }
    refreshNeeded = true;
  }

  displayController.update();

  if (!escController.update()) {
    stopWithError(F("Failed to update DShot throttle."));
  }

  const uint32_t nowMicros = micros();
  if (nowMicros - lastDisplayRefreshMicros >=
      DISPLAY_REFRESH_INTERVAL_US) {
    lastDisplayRefreshMicros = nowMicros;
    if (!displayAsleep) {
      refreshNeeded = true;
    }
  }

  if (refreshNeeded && !displayAsleep) {
    refreshDisplay();
  }

  if (!enabled &&
      !encoder.isButtonHeld() &&
      !displayAsleep &&
      millis() - lastInputTime >= DISPLAY_SLEEP_TIMEOUT) {
    configureController.leave();
    locked = true;
    escController.stopCommunication();
    refreshDisplay();
    displayController.sleep();
    displayAsleep = true;
  }
}
