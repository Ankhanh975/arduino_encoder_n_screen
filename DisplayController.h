#ifndef DISPLAY_CONTROLLER_H
#define DISPLAY_CONTROLLER_H

#include <Arduino.h>
#include <Wire.h>
#include <string.h>
#include "ConfigureController.h"
#include "Power.h"
#include "SSD1306Display.h"

class DisplayController {
public:
  DisplayController(
    SSD1306Display &display,
    TwoWire &wire,
    ConfigureController &configureController
  )
    : display(display),
      wire(wire),
      configureController(configureController) {}

  bool begin() {
    initialized = initializeDisplay();
    if (!initialized) {
      return false;
    }

    showArming();
    initialized = checkConnection();
    return initialized;
  }

  void update() {
    const unsigned long now = millis();
    if (!initialized && now - lastRecoveryAttempt >= RECOVERY_INTERVAL) {
      lastRecoveryAttempt = now;
      recover();
    }
  }

  void render(
    int value,
    bool enabled,
    bool telemetryAvailable,
    uint8_t temperatureCelsius,
    uint8_t voltageQuarterVolts,
    uint32_t electricalRpm,
    bool locked,
    bool workOutActive,
    uint16_t workOutRemainingSeconds
  ) {
    this->value = value;
    this->enabled = enabled;
    this->telemetryAvailable = telemetryAvailable;
    this->temperatureCelsius = temperatureCelsius;
    this->voltageQuarterVolts = voltageQuarterVolts;
    this->electricalRpm = electricalRpm;
    this->locked = locked;
    this->workOutActive = workOutActive;
    this->workOutRemainingSeconds = workOutRemainingSeconds;
    drawIfReady();
  }

  void sleep() {
    sleeping = true;
    if (!initialized) {
      return;
    }

    display.command(SSD1306Display::DISPLAY_OFF);
    recoverIfNeeded();
  }

  void wake() {
    sleeping = false;
    if (!initialized) {
      return;
    }

    display.command(SSD1306Display::DISPLAY_ON);
    if (recoverIfNeeded()) {
      drawIfReady();
    }
  }

  bool showError(const __FlashStringHelper *message) {
    sleeping = false;
    if (!initialized && !initializeDisplay()) {
      return false;
    }

    hasRenderedFrame = false;
    display.command(SSD1306Display::DISPLAY_ON);
    display.clearDisplay();
    display.setTextColor(SSD1306Display::WHITE, SSD1306Display::BLACK);
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println(F("ESC ERROR"));
    display.println(message);
    display.display();
    initialized = checkConnection();
    return initialized;
  }

private:
  static const uint8_t OLED_ADDRESS = 0x3C;
  static const uint8_t MOTOR_POLE_COUNT = 6;
  static const uint8_t PACK_CELL_COUNT = 3;
  static const uint16_t VOLTAGE_CALIBRATION_RAW_TENTHS = 218;
  static const uint16_t VOLTAGE_CALIBRATION_PACK_HUNDREDTHS = 1232;
  static const uint32_t I2C_CLOCK_HZ = 500000;
  static const uint32_t I2C_TIMEOUT_US = 25000;
  static const unsigned long RECOVERY_INTERVAL = 1000;
  static const unsigned long ESTIMATE_UPDATE_INTERVAL = 100;

  SSD1306Display &display;
  TwoWire &wire;
  ConfigureController &configureController;
  int value = 14;
  bool enabled = false;
  bool telemetryAvailable = false;
  uint8_t temperatureCelsius = 0;
  uint8_t voltageQuarterVolts = 0;
  uint32_t electricalRpm = 0;
  bool locked = false;
  bool workOutActive = false;
  uint16_t workOutRemainingSeconds = 0;
  bool initialized = false;
  bool sleeping = false;
  bool hasRenderedFrame = false;
  bool lastFrameLocked = false;
  bool lastFrameConfigureMode = false;
  bool lastFrameWorkOutActive = false;
  uint8_t lastRpmRows = 0;
  char lastTemperature[6] = {};
  char lastCurrent[11] = {};
  char lastVoltage[8] = {};
  char lastBattery[6] = {};
  char lastPower[8] = {};
  char lastRpm[11] = {};
  char lastThrottle[6] = {};
  unsigned long lastRecoveryAttempt = 0;
  unsigned long lastEstimateUpdate = 0;
  uint16_t estimatedPowerWatts = 0;
  uint8_t estimatedBatteryPercentage = 0;
  bool hasEstimate = false;

  bool initializeDisplay() {
    if (!display.begin(OLED_ADDRESS)) {
      return false;
    }

    hasRenderedFrame = false;
    configureController.invalidate();
    display.setRotation(1);
    display.setTextColor(SSD1306Display::WHITE, SSD1306Display::BLACK);
    return checkConnection();
  }

  bool checkConnection() {
    wire.beginTransmission(OLED_ADDRESS);
    const bool connected =
      wire.endTransmission() == 0 && !wire.getWireTimeoutFlag();
    wire.clearWireTimeoutFlag();
    return connected;
  }

  bool recoverIfNeeded() {
    if (!checkConnection()) {
      recover();
      return false;
    }
    return true;
  }

  void recover() {
    initialized = false;

    wire.end();
    wire.begin();
    wire.setClock(I2C_CLOCK_HZ);
    wire.setWireTimeout(I2C_TIMEOUT_US, true);

    if (!initializeDisplay()) {
      return;
    }

    if (sleeping) {
      display.command(SSD1306Display::DISPLAY_OFF);
    } else {
      drawFrame();
    }

    initialized = checkConnection();
  }

  void drawIfReady() {
    if (!initialized) {
      return;
    }

    drawFrame();
    recoverIfNeeded();
  }

  void showArming() {
    display.clearDisplay();
    drawCenteredText("ARMING", 1, 33);
    display.display();
  }

  uint32_t calibratedCellVoltageHundredths() const {
    const uint16_t rawVoltageTenths =
      (static_cast<uint16_t>(voltageQuarterVolts) * 25 + 5) / 10;
    const uint16_t calibrationDenominator =
      VOLTAGE_CALIBRATION_RAW_TENTHS * PACK_CELL_COUNT;
    return (
      static_cast<uint32_t>(rawVoltageTenths) *
        VOLTAGE_CALIBRATION_PACK_HUNDREDTHS +
      calibrationDenominator / 2
    ) / calibrationDenominator;
  }

  void formatVoltage(char *voltage, size_t size) const {
    if (!telemetryAvailable) {
      snprintf(voltage, size, "--V");
      return;
    }

    const uint32_t cellVoltageHundredths =
      calibratedCellVoltageHundredths();
    snprintf(
      voltage,
      size,
      "%lu.%02luV",
      static_cast<unsigned long>(cellVoltageHundredths / 100),
      static_cast<unsigned long>(cellVoltageHundredths % 100)
    );
  }

  void drawCenteredText(
    const char *text,
    uint8_t textSize,
    int16_t y
  ) {
    int16_t x;
    int16_t textY;
    uint16_t textWidth;
    uint16_t textHeight;

    display.setTextSize(textSize);
    display.getTextBounds(
      text,
      0,
      y,
      &x,
      &textY,
      &textWidth,
      &textHeight
    );

    display.setCursor((display.width() - textWidth) / 2, y);
    display.print(text);
  }

  void drawFrame() {
    display.setTextColor(SSD1306Display::WHITE, SSD1306Display::BLACK);

    if (locked) {
      drawLockScreen();
      return;
    }
    if (configureController.active()) {
      char menuVoltage[8];
      formatVoltage(menuVoltage, sizeof(menuVoltage));
      if (configureController.draw(menuVoltage)) {
        hasRenderedFrame = true;
        lastFrameLocked = false;
        lastFrameConfigureMode = true;
      }
      return;
    }

    char temperature[6];
    char current[11];
    char voltage[8];
    char battery[6];
    char power[8];
    char rpm[11];
    char throttle[6];
    formatVoltage(voltage, sizeof(voltage));

    if (telemetryAvailable) {
      const uint32_t cellVoltageHundredths =
        calibratedCellVoltageHundredths();
      const uint32_t packVoltageHundredths =
        cellVoltageHundredths * PACK_CELL_COUNT;
      const uint32_t mechanicalRpm =
        electricalRpm / (MOTOR_POLE_COUNT / 2);
      const unsigned long now = millis();
      if (!hasEstimate ||
          now - lastEstimateUpdate >= ESTIMATE_UPDATE_INTERVAL) {
        estimatedPowerWatts = powerFromRpm(mechanicalRpm);
        estimatedBatteryPercentage = estimateBatteryPercentage(
          static_cast<uint16_t>(cellVoltageHundredths)
        );
        lastEstimateUpdate = now;
        hasEstimate = true;
      }
      snprintf(
        power,
        sizeof(power),
        "%uW",
        static_cast<unsigned int>(estimatedPowerWatts)
      );
      snprintf(
        temperature,
        sizeof(temperature),
        "%uC",
        static_cast<unsigned int>(temperatureCelsius)
      );
      if (packVoltageHundredths > 0) {
        const uint32_t estimatedCurrentTenths =
          (
            static_cast<uint32_t>(estimatedPowerWatts) * 1000UL +
            packVoltageHundredths / 2
          ) / packVoltageHundredths;
        snprintf(
          current,
          sizeof(current),
          "%lu.%luA",
          static_cast<unsigned long>(estimatedCurrentTenths / 10),
          static_cast<unsigned long>(estimatedCurrentTenths % 10)
        );
      } else {
        snprintf(current, sizeof(current), "--A");
      }
      if (workOutActive) {
        snprintf(
          battery,
          sizeof(battery),
          "%u:%02u",
          static_cast<unsigned int>(workOutRemainingSeconds / 60),
          static_cast<unsigned int>(workOutRemainingSeconds % 60)
        );
      } else {
        snprintf(
          battery,
          sizeof(battery),
          "%u%%",
          static_cast<unsigned int>(estimatedBatteryPercentage)
        );
      }
      snprintf(
        rpm,
        sizeof(rpm),
        "%lu",
        static_cast<unsigned long>(
          (
            electricalRpm / (MOTOR_POLE_COUNT / 2) + 2UL
          ) / 5UL * 5UL
        )
      );
    } else {
      snprintf(temperature, sizeof(temperature), "--");
      snprintf(current, sizeof(current), "--A");
      snprintf(power, sizeof(power), "--W");
      if (workOutActive) {
        snprintf(
          battery,
          sizeof(battery),
          "%u:%02u",
          static_cast<unsigned int>(workOutRemainingSeconds / 60),
          static_cast<unsigned int>(workOutRemainingSeconds % 60)
        );
      } else {
        snprintf(battery, sizeof(battery), "--%%");
      }
      snprintf(rpm, sizeof(rpm), "--");
    }

    if (enabled) {
      snprintf(throttle, sizeof(throttle), "%d%%", value);
    } else {
      snprintf(throttle, sizeof(throttle), "OFF");
    }

    const uint8_t rpmRows = wrappedLineCount(rpm);
    const int16_t lowerPanelY = 40 + rpmRows * 8;

    if (hasRenderedFrame &&
        !lastFrameLocked &&
        !lastFrameConfigureMode &&
        strcmp(temperature, lastTemperature) == 0 &&
        strcmp(current, lastCurrent) == 0 &&
        strcmp(voltage, lastVoltage) == 0 &&
        strcmp(battery, lastBattery) == 0 &&
        strcmp(power, lastPower) == 0 &&
        workOutActive == lastFrameWorkOutActive &&
        strcmp(rpm, lastRpm) == 0 &&
        strcmp(throttle, lastThrottle) == 0) {
      return;
    }

    if (!hasRenderedFrame || lastFrameLocked || lastFrameConfigureMode) {
      display.clearDisplay();
      drawCenteredText("DUTY", 1, 0);
      drawTextRow(throttle, 8);
      drawCenteredText("RPM", 1, 24);
      int16_t rpmY = 32;
      drawWrappedCenteredText(rpm, rpmY);
      drawLowerPanel(
        lowerPanelY,
        voltage,
        current,
        power,
        temperature,
        battery,
        workOutActive
      );
    } else {
      const bool throttleChanged =
        strcmp(throttle, lastThrottle) != 0;
      const bool rpmChanged = strcmp(rpm, lastRpm) != 0;
      const bool layoutChanged = rpmRows != lastRpmRows;

      if (throttleChanged) {
        drawTextRow(throttle, 8);
      }

      if (rpmChanged) {
        const uint8_t rowsToClear =
          rpmRows > lastRpmRows ? rpmRows : lastRpmRows;
        display.fillRect(
          0,
          32,
          display.width(),
          rowsToClear * 8,
          SSD1306Display::BLACK
        );
        int16_t rpmY = 32;
        drawWrappedCenteredText(rpm, rpmY);
      }

      if (layoutChanged) {
        const int16_t oldLowerPanelY = 40 + lastRpmRows * 8;
        const int16_t clearFrom =
          oldLowerPanelY < lowerPanelY
            ? oldLowerPanelY
            : lowerPanelY;
        display.fillRect(
          0,
          clearFrom,
          display.width(),
          display.height() - clearFrom,
          SSD1306Display::BLACK
        );
        drawLowerPanel(
          lowerPanelY,
          voltage,
          current,
          power,
          temperature,
          battery,
          workOutActive
        );
      } else {
        if (workOutActive != lastFrameWorkOutActive) {
          display.fillRect(
            0,
            lowerPanelY + 32,
            display.width(),
            display.height() - lowerPanelY - 32,
            SSD1306Display::BLACK
          );
          drawLowerPanel(
            lowerPanelY,
            voltage,
            current,
            power,
            temperature,
            battery,
            workOutActive
          );
        } else {
          if (strcmp(voltage, lastVoltage) != 0) {
            drawTextRow(voltage, lowerPanelY + 8);
          }
          if (strcmp(current, lastCurrent) != 0) {
            drawTextRow(current, lowerPanelY + 16);
          }
          if (strcmp(power, lastPower) != 0) {
            drawTextRow(power, lowerPanelY + 24);
          }
          if (strcmp(temperature, lastTemperature) != 0) {
            drawTextRow(
              temperature,
              lowerPanelY + (workOutActive ? 64 : 56)
            );
          }
          if (strcmp(battery, lastBattery) != 0) {
            drawTextRow(
              battery,
              lowerPanelY + (workOutActive ? 40 : 32)
            );
          }
        }
      }
    }

    if (!display.display()) {
      return;
    }

    strcpy(lastTemperature, temperature);
    strcpy(lastCurrent, current);
    strcpy(lastVoltage, voltage);
    strcpy(lastBattery, battery);
    strcpy(lastPower, power);
    strcpy(lastRpm, rpm);
    strcpy(lastThrottle, throttle);
    lastRpmRows = rpmRows;
    hasRenderedFrame = true;
    lastFrameLocked = false;
    lastFrameConfigureMode = false;
    lastFrameWorkOutActive = workOutActive;
  }
 
  void drawLockScreen() {
    if (hasRenderedFrame && lastFrameLocked) {
      return;
    }

    display.clearDisplay();
    drawCenteredText("LOCK", 1, 0);
    drawCenteredText("ED", 1, 8);
    drawCenteredText("HOLD", 1, 24);
    drawCenteredText("AND", 1, 32);
    drawCenteredText("TURN", 1, 40);
    drawCenteredText("TO", 1, 48);
    drawCenteredText("UN", 1, 56);
    drawCenteredText("LOCK", 1, 64);

    if (!display.display()) {
      return;
    }

    hasRenderedFrame = true;
    lastFrameLocked = true;
    lastFrameConfigureMode = false;
  }

  uint8_t wrappedLineCount(const char *text) {
    const uint8_t maxCharacters = display.width() / 6;
    const size_t textLength = strlen(text);
    return static_cast<uint8_t>(
      (textLength + maxCharacters - 1) / maxCharacters
    );
  }

  void drawTextRow(const char *text, int16_t y) {
    display.fillRect(
      0,
      y,
      display.width(),
      8,
      SSD1306Display::BLACK
    );
    drawCenteredText(text, 1, y);
  }

  void drawLowerPanel(
    int16_t y,
    const char *voltage,
    const char *current,
    const char *power,
    const char *temperature,
    const char *battery,
    bool workOutActive
  ) {
    drawCenteredText("BAT", 1, y);
    drawCenteredText(voltage, 1, y + 8);
    drawCenteredText(current, 1, y + 16);
    drawCenteredText(power, 1, y + 24);
    if (workOutActive) {
      drawCenteredText("TIME", 1, y + 32);
      drawCenteredText(battery, 1, y + 40);
    } else {
      drawCenteredText(battery, 1, y + 32);
    }
    const int16_t temperatureLabelY = y + (workOutActive ? 56 : 48);
    drawCenteredText("TEMP", 1, temperatureLabelY);
    drawCenteredText(temperature, 1, temperatureLabelY + 8);
  }

  void drawWrappedCenteredText(const char *text, int16_t &y) {
    const uint8_t maxCharacters = display.width() / 6;
    while (*text) {
      char line[6];
      uint8_t length = 0;
      while (*text && length < maxCharacters) {
        line[length++] = *text++;
      }
      line[length] = '\0';
      drawCenteredText(line, 1, y);
      y += 8;
    }
  }

};

#endif
