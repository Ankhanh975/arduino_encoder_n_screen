#ifndef CONFIGURE_CONTROLLER_H
#define CONFIGURE_CONTROLLER_H

#include <Arduino.h>
#include <EEPROM.h>
#include <string.h>
#include "SSD1306Display.h"

class ConfigureController {
public:
  enum class Action : uint8_t {
    None,
    StartFan,
    StartWorkOut,
    Lock
  };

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

    const uint8_t storedNoLock = EEPROM.read(EEPROM_NO_LOCK_ADDRESS);
    noLock = storedNoLock == 1;
    if (storedNoLock > 1) {
      EEPROM.update(EEPROM_NO_LOCK_ADDRESS, 0);
    }

    uint16_t storedPeriod = 0;
    EEPROM.get(EEPROM_PERIOD_ADDRESS, storedPeriod);
    if ((storedPeriod & 0xff00U) == 0xff00U &&
        (storedPeriod & 0xffU) >= 1 && (storedPeriod & 0xffU) <= 50) {
      // Convert the previous single-byte, 100 ms setting.
      storedPeriod = (storedPeriod & 0xffU) * 10U;
      EEPROM.put(EEPROM_PERIOD_ADDRESS, storedPeriod);
    }
    periodUnits = storedPeriod >= MIN_PERIOD_UNITS && storedPeriod <= MAX_PERIOD_UNITS
      ? storedPeriod : DEFAULT_PERIOD_UNITS;
    invalidate();
  }

  unsigned long getThrottlePeriodMs() const {
    return static_cast<unsigned long>(periodUnits) * 10UL;
  }

  uint8_t getRampRate() const {
    return rampRate;
  }

  bool getNoLock() const {
    return noLock;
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
    selectedSettingsItem = SETTINGS_RAMP_ITEM;
    editing = false;
    settingsMenu = false;
    workOutSettings = false;
    editingWorkOutSettings = false;
    isDemoSettings = false;
    invalidate();
  }

  void leave() {
    isActive = false;
    editing = false;
    settingsMenu = false;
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

    if (settingsMenu) {
      if (editing) {
        const int next = constrain(
          static_cast<int>(editValue) + detents * (selectedSettingsItem == SETTINGS_PERIOD_ITEM ? 5 : 1),
          selectedSettingsItem == SETTINGS_PERIOD_ITEM ? MIN_PERIOD_UNITS : MIN_RAMP_RATE,
          selectedSettingsItem == SETTINGS_PERIOD_ITEM ? MAX_PERIOD_UNITS : MAX_RAMP_RATE
        );
        if (next == editValue) {
          return false;
        }
        editValue = static_cast<uint16_t>(next);
      } else {
        const int next = constrain(
          static_cast<int>(selectedSettingsItem) - detents,
          0,
          SETTINGS_ITEM_COUNT - 1
        );
        if (next == selectedSettingsItem) {
          return false;
        }
        selectedSettingsItem = static_cast<uint8_t>(next);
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

  Action click() {
    if (!isActive) {
      return Action::None;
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
        return Action::StartWorkOut;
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
      return Action::None;
    }

    if (settingsMenu) {
      if (editing) {
        saveValue();
        editing = false;
      } else if (selectedSettingsItem == SETTINGS_BACK_ITEM) {
        settingsMenu = false;
      } else if (selectedSettingsItem == SETTINGS_NO_LOCK_ITEM) {
        noLock = !noLock;
        EEPROM.update(EEPROM_NO_LOCK_ADDRESS, noLock ? 1 : 0);
      } else {
        editValue = selectedSettingsItem == SETTINGS_PERIOD_ITEM ? periodUnits : rampRate;
        editing = true;
      }
      return Action::None;
    }

    if (selectedItem == RUN_ITEM) {
      leave();
      return Action::StartFan;
    } else if (selectedItem == SETTINGS_ITEM) {
      settingsMenu = true;
      selectedSettingsItem = SETTINGS_RAMP_ITEM;
    } else if (selectedItem == WORK_OUT_ITEM) {
      workOutSettings = true;
      isDemoSettings = false;
      selectedWorkOutItem = WORK_OUT_RUN_ITEM;
      editingWorkOutSettings = false;
      invalidate();
    } else if (selectedItem == DEMO_ITEM) {
      workOutSettings = true;
      isDemoSettings = true;
      selectedWorkOutItem = WORK_OUT_RUN_ITEM;
      editingWorkOutSettings = false;
      invalidate();
    } else if (selectedItem == LOCK_ITEM) {
      return Action::Lock;
    }
    return Action::None;
  }

  void invalidate() {
    hasDrawnFrame = false;
  }

  bool draw(const char *voltage) {
    if (!isActive) {
      return true;
    }
    if (isFrameUnchanged(voltage)) {
      return true;
    }

    display.clearDisplay();
    display.setTextColor(SSD1306Display::WHITE, SSD1306Display::BLACK);
    if (workOutSettings) {
      drawCenteredText(
        isDemoSettings ? "DEMO" : "WORK",
        WORK_OUT_SETTINGS_TITLE_Y
      );
      drawCenteredText(
        selectedWorkOutItem == WORK_OUT_RUN_ITEM ? ">RUN" : " RUN",
        WORK_OUT_SETTINGS_FIRST_ROW_Y
      );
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
        WORK_OUT_SETTINGS_FIRST_ROW_Y + WORK_OUT_SETTINGS_ROW_SPACING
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
        WORK_OUT_SETTINGS_FIRST_ROW_Y + 2 * WORK_OUT_SETTINGS_ROW_SPACING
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
        WORK_OUT_SETTINGS_FIRST_ROW_Y +
          3 * WORK_OUT_SETTINGS_ROW_SPACING
      );
      drawCenteredText(
        selectedWorkOutItem == WORK_OUT_BACK_ITEM ? ">BACK" : " BACK",
        WORK_OUT_SETTINGS_FIRST_ROW_Y +
          3 * WORK_OUT_SETTINGS_ROW_SPACING +
          WORK_OUT_SETTINGS_ACTION_SPACING
      );
    } else if (settingsMenu) {
      drawCenteredText("SETUP", 0);
      char line[20];
      snprintf(line, sizeof(line), "%cRAMP: %u",
        selectedSettingsItem == SETTINGS_RAMP_ITEM ? (editing ? '*' : '>') : ' ',
        static_cast<unsigned int>(editing && selectedSettingsItem == SETTINGS_RAMP_ITEM ? editValue : rampRate));
      drawCenteredText(line, 24);
      snprintf(line, sizeof(line), "%cNoLK: %s",
        selectedSettingsItem == SETTINGS_NO_LOCK_ITEM ? '>' : ' ',
        noLock ? "ON" : "OFF");
      drawCenteredText(line, 44);
      const uint16_t shownPeriod = editing && selectedSettingsItem == SETTINGS_PERIOD_ITEM
        ? editValue : periodUnits;
      if (shownPeriod == 0) {
        snprintf(line, sizeof(line), "%cPER: OFF",
          selectedSettingsItem == SETTINGS_PERIOD_ITEM ? (editing ? '*' : '>') : ' ');
      } else {
        snprintf(line, sizeof(line), "%cPER: %ums",
          selectedSettingsItem == SETTINGS_PERIOD_ITEM ? (editing ? '*' : '>') : ' ',
          static_cast<unsigned int>(shownPeriod * 10U));
      }
      drawCenteredText(line, 64);
      drawCenteredText(
        selectedSettingsItem == SETTINGS_BACK_ITEM ? ">BACK" : " BACK",
        96
      );
      drawCenteredText(voltage, 116);
    } else {
      drawCenteredText("MENU", 6);
      const uint8_t firstVisibleItem =
        selectedItem >= MENU_VISIBLE_ITEM_COUNT
          ? selectedItem - MENU_VISIBLE_ITEM_COUNT + 1
          : 0;
      int16_t itemY = MENU_LIST_START_Y;
      for (uint8_t row = 0; row < MENU_VISIBLE_ITEM_COUNT; ++row) {
        const uint8_t item = firstVisibleItem + row;
        if (item >= MENU_ITEM_COUNT) {
          break;
        }
        drawMenuItem(item, itemY);
        itemY += menuItemHeight(item);
      }
      drawCenteredText(voltage, 116);
    }

    if (!display.display()) {
      return false;
    }

    saveDrawnFrame(voltage);
    return true;
  }

private:
  static const uint8_t RUN_ITEM = 0;
  static const uint8_t WORK_OUT_ITEM = 1;
  static const uint8_t DEMO_ITEM = WORK_OUT_ITEM + 1;
  static const uint8_t LOCK_ITEM = DEMO_ITEM + 1;
  static const uint8_t SETTINGS_ITEM = LOCK_ITEM + 1;
  static const uint8_t MENU_ITEM_COUNT = SETTINGS_ITEM + 1;
  static const uint8_t MENU_VISIBLE_ITEM_COUNT = 4;
  static const uint8_t MENU_LIST_START_Y = 24;
  static const uint8_t MENU_TWO_LINE_OFFSET = 8;
  static const uint8_t MENU_SINGLE_LINE_HEIGHT = 20;
  static const uint8_t MENU_TWO_LINE_HEIGHT = 28;
  static const uint8_t WORK_OUT_SETTINGS_TITLE_Y = 0;
  static const uint8_t WORK_OUT_SETTINGS_FIRST_ROW_Y = 16;
  static const uint8_t WORK_OUT_SETTINGS_ROW_SPACING = 24;
  static const uint8_t WORK_OUT_SETTINGS_ACTION_SPACING = 28;
  static const uint8_t SETTINGS_RAMP_ITEM = 0;
  static const uint8_t SETTINGS_NO_LOCK_ITEM = 1;
  static const uint8_t SETTINGS_PERIOD_ITEM = 2;
  static const uint8_t SETTINGS_BACK_ITEM = 3;
  static const uint8_t SETTINGS_ITEM_COUNT = SETTINGS_BACK_ITEM + 1;
  static const uint8_t WORK_OUT_RUN_ITEM = 0;
  static const uint8_t WORK_OUT_DURATION_ITEM = 1;
  static const uint8_t WORK_OUT_START_ITEM = 2;
  static const uint8_t WORK_OUT_END_ITEM = 3;
  static const uint8_t WORK_OUT_BACK_ITEM = 4;
  static const uint8_t WORK_OUT_ITEM_COUNT = WORK_OUT_BACK_ITEM + 1;
  static const uint8_t MIN_RAMP_RATE = 1;
  static const uint8_t MAX_RAMP_RATE = 10;
  static const uint8_t DEFAULT_RAMP_RATE = 5;
  static const uint16_t MIN_WORK_OUT_DURATION_SECONDS = 10;
  static const uint16_t MIN_DEMO_DURATION_SECONDS = 1;
  static const uint16_t MAX_WORK_OUT_DURATION_SECONDS = 5990;
  static const int EEPROM_RAMP_RATE_ADDRESS = 2;
  static const int EEPROM_NO_LOCK_ADDRESS = 3;
  static const int EEPROM_PERIOD_ADDRESS = 4;
  static const uint16_t MIN_PERIOD_UNITS = 0;
  static const uint16_t MAX_PERIOD_UNITS = 500;
  static const uint16_t DEFAULT_PERIOD_UNITS = 200;

  SSD1306Display &display;
  uint8_t rampRate = DEFAULT_RAMP_RATE;
  uint16_t periodUnits = DEFAULT_PERIOD_UNITS;
  bool noLock = false;
  uint16_t workOutDurationSeconds = 420;
  uint8_t workOutStartPercent = 25;
  uint8_t workOutEndPercent = 50;
  uint16_t demoDurationSeconds = 15;
  uint8_t demoStartPercent = 25;
  uint8_t demoEndPercent = 90;
  uint8_t selectedItem = 0;
  uint8_t selectedSettingsItem = SETTINGS_RAMP_ITEM;
  uint8_t selectedWorkOutItem = 0;
  uint16_t editValue = 0;
  uint16_t editWorkOutValue = 0;
  bool isActive = false;
  bool editing = false;
  bool settingsMenu = false;
  bool workOutSettings = false;
  bool editingWorkOutSettings = false;
  bool isDemoSettings = false;
  bool hasDrawnFrame = false;
  char lastVoltage[8] = {};
  uint8_t lastSelectedItem = 0;
  uint8_t lastSelectedSettingsItem = 0;
  uint8_t lastSelectedWorkOutItem = 0;
  uint8_t lastRampRate = 0;
  uint16_t lastPeriodUnits = 0;
  uint16_t lastWorkOutDurationSeconds = 0;
  uint8_t lastWorkOutStartPercent = 0;
  uint8_t lastWorkOutEndPercent = 0;
  uint16_t lastDemoDurationSeconds = 0;
  uint8_t lastDemoStartPercent = 0;
  uint8_t lastDemoEndPercent = 0;
  bool lastNoLock = false;
  uint16_t lastEditValue = 0;
  uint16_t lastEditWorkOutValue = 0;
  bool lastEditing = false;
  bool lastSettingsMenu = false;
  bool lastWorkOutSettings = false;
  bool lastEditingWorkOutSettings = false;
  bool lastIsDemoSettings = false;

  bool isFrameUnchanged(const char *voltage) const {
    return hasDrawnFrame &&
      strcmp(voltage, lastVoltage) == 0 &&
      selectedItem == lastSelectedItem &&
      selectedSettingsItem == lastSelectedSettingsItem &&
      selectedWorkOutItem == lastSelectedWorkOutItem &&
      rampRate == lastRampRate &&
      periodUnits == lastPeriodUnits &&
      workOutDurationSeconds == lastWorkOutDurationSeconds &&
      workOutStartPercent == lastWorkOutStartPercent &&
      workOutEndPercent == lastWorkOutEndPercent &&
      demoDurationSeconds == lastDemoDurationSeconds &&
      demoStartPercent == lastDemoStartPercent &&
      demoEndPercent == lastDemoEndPercent &&
      noLock == lastNoLock &&
      editValue == lastEditValue &&
      editWorkOutValue == lastEditWorkOutValue &&
      editing == lastEditing &&
      settingsMenu == lastSettingsMenu &&
      workOutSettings == lastWorkOutSettings &&
      editingWorkOutSettings == lastEditingWorkOutSettings &&
      isDemoSettings == lastIsDemoSettings;
  }

  void saveDrawnFrame(const char *voltage) {
    hasDrawnFrame = true;
    strcpy(lastVoltage, voltage);
    lastSelectedItem = selectedItem;
    lastSelectedSettingsItem = selectedSettingsItem;
    lastSelectedWorkOutItem = selectedWorkOutItem;
    lastRampRate = rampRate;
    lastPeriodUnits = periodUnits;
    lastWorkOutDurationSeconds = workOutDurationSeconds;
    lastWorkOutStartPercent = workOutStartPercent;
    lastWorkOutEndPercent = workOutEndPercent;
    lastDemoDurationSeconds = demoDurationSeconds;
    lastDemoStartPercent = demoStartPercent;
    lastDemoEndPercent = demoEndPercent;
    lastNoLock = noLock;
    lastEditValue = editValue;
    lastEditWorkOutValue = editWorkOutValue;
    lastEditing = editing;
    lastSettingsMenu = settingsMenu;
    lastWorkOutSettings = workOutSettings;
    lastEditingWorkOutSettings = editingWorkOutSettings;
    lastIsDemoSettings = isDemoSettings;
  }

  void saveValue() {
    if (selectedSettingsItem == SETTINGS_PERIOD_ITEM) {
      periodUnits = editValue;
      EEPROM.put(EEPROM_PERIOD_ADDRESS, periodUnits);
    } else {
      rampRate = editValue;
      EEPROM.update(EEPROM_RAMP_RATE_ADDRESS, editValue);
    }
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

  void drawMenuItem(uint8_t item, int16_t y) {
    const bool selected = selectedItem == item;
    const char *label = "";
    if (item == RUN_ITEM) {
      label = selected ? ">RUN" : " RUN";
    } else if (item == WORK_OUT_ITEM) {
      drawCenteredText(selected ? ">WORK" : " WORK", y);
      drawCenteredText(" OUT", y + MENU_TWO_LINE_OFFSET);
      return;
    } else if (item == DEMO_ITEM) {
      label = selected ? ">DEMO" : " DEMO";
    } else if (item == SETTINGS_ITEM) {
      drawCenteredText(selected ? ">SET" : " SET", y);
      drawCenteredText("TING", y + MENU_TWO_LINE_OFFSET);
      return;
    } else if (item == LOCK_ITEM) {
      label = selected ? ">LOCK" : " LOCK";
    }
    drawCenteredText(label, y);
  }

  int16_t menuItemHeight(uint8_t item) const {
    if (item == WORK_OUT_ITEM || item == SETTINGS_ITEM) {
      return MENU_TWO_LINE_HEIGHT;
    }
    return MENU_SINGLE_LINE_HEIGHT;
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
