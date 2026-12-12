#ifndef CONFIGURE_CONTROLLER_H
#define CONFIGURE_CONTROLLER_H

#include <Arduino.h>
#include <EEPROM.h>
#include "SSD1306Display.h"

class ConfigureController {
public:
  explicit ConfigureController(SSD1306Display &display)
    : display(display) {}

  void begin() {
    const uint8_t storedValue = EEPROM.read(EEPROM_RAMP_RATE_ADDRESS);
    if (storedValue >= MIN_RAMP_RATE && storedValue <= MAX_RAMP_RATE) {
      rampRate = storedValue;
    } else {
      rampRate = DEFAULT_RAMP_RATE;
      EEPROM.update(EEPROM_RAMP_RATE_ADDRESS, rampRate);
    }

    invalidate();
  }

  uint8_t getRampRate() const {
    return rampRate;
  }

  uint16_t getWorkOutDurationSeconds() const {
    return isDemoSettings
      ? demoDurationSeconds
      : workOutDurationSeconds;
  }

  uint8_t getWorkOutStartPercent() const {
    return isDemoSettings
      ? demoStartPercent
      : workOutStartPercent;
  }

  uint8_t getWorkOutEndPercent() const {
    return isDemoSettings
      ? demoEndPercent
      : workOutEndPercent;
  }

  bool active() const {
    return isActive;
  }

  void enter() {
    isActive = true;
    selectedItem = 0;
    editing = false;
    workOutSettings = false;
    editingWorkOutSettings = false;
    isDemoSettings = false;
    invalidate();
  }

  void leave() {
    isActive = false;
    editing = false;
    workOutSettings = false;
    editingWorkOutSettings = false;
    invalidate();
  }

  bool rotate(int detents) {
    if (!isActive || detents == 0) {
      return false;
    }

    if (workOutSettings) {
      if (editingWorkOutSettings) {
        const int next = selectedWorkOutItem == WORK_OUT_DURATION_ITEM
          ? constrain(
              static_cast<int>(editWorkOutValue) +
                detents * (isDemoSettings ? 1 : 10),
              isDemoSettings
                ? MIN_DEMO_DURATION_SECONDS
                : MIN_WORK_OUT_DURATION_SECONDS,
              MAX_WORK_OUT_DURATION_SECONDS
            )
          : constrain(
              static_cast<int>(editWorkOutValue) + detents * 2,
              0,
              100
            );
        if (next == editWorkOutValue) {
          return false;
        }
        editWorkOutValue = static_cast<uint16_t>(next);
      } else {
        const int next = constrain(
          static_cast<int>(selectedWorkOutItem) - detents,
          0,
          WORK_OUT_ITEM_COUNT - 1
        );
        if (next == selectedWorkOutItem) {
          return false;
        }
        selectedWorkOutItem = static_cast<uint8_t>(next);
      }
      return true;
    }

    const int limit = editing
      ? MAX_RAMP_RATE
      : MENU_ITEM_COUNT - 1;
    const int minimum = editing ? MIN_RAMP_RATE : 0;
    const int current = editing ? editValue : selectedItem;
    const int step = editing ? detents : -detents;
    const int next = constrain(current + step, minimum, limit);
    if (next == current) {
      return false;
    }

    if (editing) {
      editValue = static_cast<uint8_t>(next);
    } else {
      selectedItem = static_cast<uint8_t>(next);
    }
    return true;
  }

  bool click() {
    if (!isActive) {
      return false;
    }

    if (workOutSettings) {
      if (editingWorkOutSettings) {
        if (selectedWorkOutItem == WORK_OUT_DURATION_ITEM) {
          if (isDemoSettings) {
            demoDurationSeconds = editWorkOutValue;
          } else {
            workOutDurationSeconds = editWorkOutValue;
          }
        } else if (selectedWorkOutItem == WORK_OUT_START_ITEM) {
          if (isDemoSettings) {
            demoStartPercent = static_cast<uint8_t>(editWorkOutValue);
          } else {
            workOutStartPercent = static_cast<uint8_t>(editWorkOutValue);
          }
        } else {
          if (isDemoSettings) {
            demoEndPercent = static_cast<uint8_t>(editWorkOutValue);
          } else {
            workOutEndPercent = static_cast<uint8_t>(editWorkOutValue);
          }
        }
        editingWorkOutSettings = false;
      } else if (selectedWorkOutItem == WORK_OUT_RUN_ITEM) {
        leave();
        return true;
      } else if (selectedWorkOutItem == WORK_OUT_BACK_ITEM) {
        workOutSettings = false;
      } else {
        if (selectedWorkOutItem == WORK_OUT_DURATION_ITEM) {
          editWorkOutValue = isDemoSettings
            ? demoDurationSeconds
            : workOutDurationSeconds;
        } else if (selectedWorkOutItem == WORK_OUT_START_ITEM) {
          editWorkOutValue = isDemoSettings
            ? demoStartPercent
            : workOutStartPercent;
        } else {
          editWorkOutValue = isDemoSettings
            ? demoEndPercent
            : workOutEndPercent;
        }
        editingWorkOutSettings = true;
      }
      return false;
    }

    if (editing) {
      saveValue();
      editing = false;
    } else if (selectedItem == EXIT_ITEM) {
      leave();
    } else if (selectedItem == WORK_OUT_ITEM) {
      workOutSettings = true;
      isDemoSettings = false;
      selectedWorkOutItem = WORK_OUT_DURATION_ITEM;
      editingWorkOutSettings = false;
      invalidate();
    } else if (selectedItem == DEMO_ITEM) {
      workOutSettings = true;
      isDemoSettings = true;
      selectedWorkOutItem = WORK_OUT_DURATION_ITEM;
      editingWorkOutSettings = false;
      invalidate();
    } else {
      editValue = rampRate;
      editing = true;
    }
    return false;
  }

  void invalidate() {
    hasDrawnFrame = false;
  }

  bool draw() {
    if (!isActive) {
      return true;
    }
    if (isFrameUnchanged()) {
      return true;
    }

    display.clearDisplay();
    display.setTextColor(SSD1306Display::WHITE, SSD1306Display::BLACK);
    if (workOutSettings) {
      drawCenteredText(isDemoSettings ? "DEMO" : "WORK", 0);
      drawWorkOutSetting(
        "TIME",
        WORK_OUT_DURATION_ITEM,
        formatWorkOutDuration(
          editingWorkOutSettings &&
              selectedWorkOutItem == WORK_OUT_DURATION_ITEM
            ? editWorkOutValue
            : (isDemoSettings
                ? demoDurationSeconds
                : workOutDurationSeconds)
        ),
        16
      );
      drawWorkOutSetting(
        "FROM",
        WORK_OUT_START_ITEM,
        formatWorkOutPercent(
          editingWorkOutSettings &&
              selectedWorkOutItem == WORK_OUT_START_ITEM
            ? editWorkOutValue
            : (isDemoSettings
                ? demoStartPercent
                : workOutStartPercent)
        ),
        40
      );
      drawWorkOutSetting(
        "TO",
        WORK_OUT_END_ITEM,
        formatWorkOutPercent(
          editingWorkOutSettings &&
              selectedWorkOutItem == WORK_OUT_END_ITEM
            ? editWorkOutValue
            : (isDemoSettings
                ? demoEndPercent
                : workOutEndPercent)
        ),
        64
      );
      drawCenteredText(
        selectedWorkOutItem == WORK_OUT_RUN_ITEM ? ">RUN" : " RUN",
        96
      );
      drawCenteredText(
        selectedWorkOutItem == WORK_OUT_BACK_ITEM ? ">BACK" : " BACK",
        112
      );
    } else if (editing) {
      drawCenteredText("EDIT", 6);
      drawCenteredText("RAMP", 30);
      drawCenteredText("RATE", 50);

      char valueAndMaximum[7];
      snprintf(
        valueAndMaximum,
        sizeof(valueAndMaximum),
        "%u/%u",
        static_cast<unsigned int>(editValue),
        static_cast<unsigned int>(MAX_RAMP_RATE)
      );
      drawCenteredText(valueAndMaximum, 72);
    } else {
      drawCenteredText("MENU", 6);
      drawCenteredText("RAMP", 28);
      char rampValue[5];
      snprintf(
        rampValue,
        sizeof(rampValue),
        "%c%u",
        selectedItem == RAMP_ITEM ? '>' : ' ',
        static_cast<unsigned int>(rampRate)
      );
      drawCenteredText(rampValue, 40);
      drawCenteredText(
        selectedItem == WORK_OUT_ITEM ? ">WORK" : " WORK",
        62
      );
      drawCenteredText("OUT", 70);
      drawCenteredText(
        selectedItem == DEMO_ITEM ? ">DEMO" : " DEMO",
        86
      );
      drawCenteredText(selectedItem == EXIT_ITEM ? ">EXIT" : " EXIT", 108);
    }

    if (!display.display()) {
      return false;
    }

    saveDrawnFrame();
    return true;
  }

private:
  static const uint8_t RAMP_ITEM = 0;
  static const uint8_t WORK_OUT_ITEM = 1;
  static const uint8_t DEMO_ITEM = WORK_OUT_ITEM + 1;
  static const uint8_t EXIT_ITEM = DEMO_ITEM + 1;
  static const uint8_t MENU_ITEM_COUNT = EXIT_ITEM + 1;
  static const uint8_t WORK_OUT_DURATION_ITEM = 0;
  static const uint8_t WORK_OUT_START_ITEM = 1;
  static const uint8_t WORK_OUT_END_ITEM = 2;
  static const uint8_t WORK_OUT_RUN_ITEM = 3;
  static const uint8_t WORK_OUT_BACK_ITEM = 4;
  static const uint8_t WORK_OUT_ITEM_COUNT = WORK_OUT_BACK_ITEM + 1;
  static const uint8_t MIN_RAMP_RATE = 1;
  static const uint8_t MAX_RAMP_RATE = 10;
  static const uint8_t DEFAULT_RAMP_RATE = 5;
  static const uint16_t MIN_WORK_OUT_DURATION_SECONDS = 10;
  static const uint16_t MIN_DEMO_DURATION_SECONDS = 1;
  static const uint16_t MAX_WORK_OUT_DURATION_SECONDS = 5990;
  static const int EEPROM_RAMP_RATE_ADDRESS = 2;

  SSD1306Display &display;
  uint8_t rampRate = DEFAULT_RAMP_RATE;
  uint16_t workOutDurationSeconds = 340;
  uint8_t workOutStartPercent = 25;
  uint8_t workOutEndPercent = 50;
  uint16_t demoDurationSeconds = 15;
  uint8_t demoStartPercent = 25;
  uint8_t demoEndPercent = 90;
  uint8_t selectedItem = 0;
  uint8_t selectedWorkOutItem = 0;
  uint8_t editValue = 0;
  uint16_t editWorkOutValue = 0;
  bool isActive = false;
  bool editing = false;
  bool workOutSettings = false;
  bool editingWorkOutSettings = false;
  bool isDemoSettings = false;
  bool hasDrawnFrame = false;
  uint8_t lastSelectedItem = 0;
  uint8_t lastSelectedWorkOutItem = 0;
  uint8_t lastRampRate = 0;
  uint16_t lastWorkOutDurationSeconds = 0;
  uint8_t lastWorkOutStartPercent = 0;
  uint8_t lastWorkOutEndPercent = 0;
  uint16_t lastDemoDurationSeconds = 0;
  uint8_t lastDemoStartPercent = 0;
  uint8_t lastDemoEndPercent = 0;
  uint8_t lastEditValue = 0;
  uint16_t lastEditWorkOutValue = 0;
  bool lastEditing = false;
  bool lastWorkOutSettings = false;
  bool lastEditingWorkOutSettings = false;
  bool lastIsDemoSettings = false;

  bool isFrameUnchanged() const {
    return hasDrawnFrame &&
      selectedItem == lastSelectedItem &&
      selectedWorkOutItem == lastSelectedWorkOutItem &&
      rampRate == lastRampRate &&
      workOutDurationSeconds == lastWorkOutDurationSeconds &&
      workOutStartPercent == lastWorkOutStartPercent &&
      workOutEndPercent == lastWorkOutEndPercent &&
      demoDurationSeconds == lastDemoDurationSeconds &&
      demoStartPercent == lastDemoStartPercent &&
      demoEndPercent == lastDemoEndPercent &&
      editValue == lastEditValue &&
      editWorkOutValue == lastEditWorkOutValue &&
      editing == lastEditing &&
      workOutSettings == lastWorkOutSettings &&
      editingWorkOutSettings == lastEditingWorkOutSettings &&
      isDemoSettings == lastIsDemoSettings;
  }

  void saveDrawnFrame() {
    hasDrawnFrame = true;
    lastSelectedItem = selectedItem;
    lastSelectedWorkOutItem = selectedWorkOutItem;
    lastRampRate = rampRate;
    lastWorkOutDurationSeconds = workOutDurationSeconds;
    lastWorkOutStartPercent = workOutStartPercent;
    lastWorkOutEndPercent = workOutEndPercent;
    lastDemoDurationSeconds = demoDurationSeconds;
    lastDemoStartPercent = demoStartPercent;
    lastDemoEndPercent = demoEndPercent;
    lastEditValue = editValue;
    lastEditWorkOutValue = editWorkOutValue;
    lastEditing = editing;
    lastWorkOutSettings = workOutSettings;
    lastEditingWorkOutSettings = editingWorkOutSettings;
    lastIsDemoSettings = isDemoSettings;
  }

  void saveValue() {
    rampRate = editValue;
    EEPROM.update(EEPROM_RAMP_RATE_ADDRESS, editValue);
  }

  const char *formatWorkOutDuration(uint16_t durationSeconds) {
    static char duration[6];
    snprintf(
      duration,
      sizeof(duration),
      "%02u:%02u",
      static_cast<unsigned int>(durationSeconds / 60),
      static_cast<unsigned int>(durationSeconds % 60)
    );
    return duration;
  }

  const char *formatWorkOutPercent(uint16_t percent) {
    static char value[5];
    snprintf(
      value,
      sizeof(value),
      "%u%%",
      static_cast<unsigned int>(percent)
    );
    return value;
  }

  void drawWorkOutSetting(
    const char *label,
    uint8_t item,
    const char *value,
    int16_t y
  ) {
    char selectedLabel[6];
    snprintf(
      selectedLabel,
      sizeof(selectedLabel),
      "%c%s",
      selectedWorkOutItem == item
        ? (editingWorkOutSettings ? '*' : '>')
        : ' ',
      label
    );
    drawCenteredText(selectedLabel, y);
    drawCenteredText(value, y + 8);
  }

  void drawCenteredText(const char *text, int16_t y) {
    int16_t x;
    int16_t textY;
    uint16_t textWidth;
    uint16_t textHeight;

    display.setTextSize(1);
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
};

#endif
