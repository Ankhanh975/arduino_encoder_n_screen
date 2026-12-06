#include <Wire.h>
#if defined(__AVR_ATmega328P__)
#include <avr/interrupt.h>
#include <avr/sleep.h>
#endif
#include "BiDirectionalDShot/src/BiDirectionalDShot.h"
#include "BiDirectionalDShot/src/BiDirectionalDShot.cpp"
#include "ConfigureController.h"
#include "DisplayController.h"
#include "EncoderController.h"
#include "EscController.h"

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

void sleepDisplay() {
  if (!displayAsleep) {
    displayController.sleep();
    displayAsleep = true;
  }
}

void sleepWhileLocked() {
#if defined(__AVR_ATmega328P__)
  if (!locked || !encoder.enableButtonWakeOnly()) {
    return;
  }

  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  cli();
  if (locked && digitalRead(SW_PIN) == HIGH) {
    sleep_enable();
    sei();
    sleep_cpu();
    sleep_disable();
  } else {
    sei();
  }
  encoder.resumeRotationInterrupts();
#endif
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
    wakeDisplay();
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

    if (wasAsleep &&
        !locked &&
        buttonEvent != EncoderController::ButtonEvent::LongClick) {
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
      sleepDisplay();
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
    sleepDisplay();
  }

  if (locked && digitalRead(SW_PIN) == HIGH) {
    sleepWhileLocked();
  }
}
