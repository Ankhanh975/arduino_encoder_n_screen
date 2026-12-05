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
    for (uint8_t i = 0; i < DUMMY_SETTING_COUNT; ++i) {
      const int address = EEPROM_BASE_ADDRESS + i;
      const uint8_t storedValue = EEPROM.read(address);
      if (storedValue <= MAX_SETTING_VALUE) {
        values[i] = storedValue;
      } else {
        values[i] = 0;
        EEPROM.update(address, values[i]);
      }
    }

    invalidate();
  }

  bool active() const {
    return isActive;
  }

  void enter() {
    isActive = true;
    selectedItem = 0;
    editing = false;
    invalidate();
  }

  void leave() {
    isActive = false;
    editing = false;
    invalidate();
  }

  bool rotate(int detents) {
    if (!isActive || detents == 0) {
      return false;
    }

    const int limit = editing
      ? MAX_SETTING_VALUE
      : MENU_ITEM_COUNT - 1;
    const int current = editing ? editValue : selectedItem;
    const int step = editing ? detents * 2 : detents;
    const int next = constrain(current + step, 0, limit);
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

  void click() {
    if (!isActive) {
      return;
    }

    if (editing) {
      saveValue();
      editing = false;
    } else if (selectedItem == EXIT_ITEM) {
      leave();
    } else {
      editValue = values[selectedItem];
      editing = true;
    }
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
    if (editing) {
      drawCenteredText("EDIT", 0);
      drawCenteredText(
        selectedItem == 0 ? "DUMMY ROW 1" : "DUMMY ROW 2",
        8
      );
      drawCenteredText("VALUE", 16);

      char value[4];
      snprintf(
        value,
        sizeof(value),
        "%u",
        static_cast<unsigned int>(editValue)
      );
      char valueAndRange[16];
      snprintf(valueAndRange, sizeof(valueAndRange), "%s / 0-10", value);
      drawCenteredText(valueAndRange, 24);
    } else {
      drawCenteredText("MENU", 0);
      char menuItem[14];
      snprintf(
        menuItem,
        sizeof(menuItem),
        "%c1:%u  %c2:%u",
        selectedItem == 0 ? '>' : ' ',
        static_cast<unsigned int>(values[0]),
        selectedItem == 1 ? '>' : ' ',
        static_cast<unsigned int>(values[1])
      );
      drawCenteredText(menuItem, 16);

      char exitItem[6];
      snprintf(
        exitItem,
        sizeof(exitItem),
        "%cEXIT",
        selectedItem == EXIT_ITEM ? '>' : ' '
      );
      drawCenteredText(exitItem, 24);
    }

    if (!display.display()) {
      return false;
    }

    saveDrawnFrame();
    return true;
  }

private:
  static const uint8_t DUMMY_SETTING_COUNT = 2;
  static const uint8_t EXIT_ITEM = DUMMY_SETTING_COUNT;
  static const uint8_t MENU_ITEM_COUNT = DUMMY_SETTING_COUNT + 1;
  static const uint8_t MAX_SETTING_VALUE = 10;
  static const int EEPROM_BASE_ADDRESS = 0;

  SSD1306Display &display;
  uint8_t values[DUMMY_SETTING_COUNT] = {};
  uint8_t selectedItem = 0;
  uint8_t editValue = 0;
  bool isActive = false;
  bool editing = false;
  bool hasDrawnFrame = false;
  uint8_t lastSelectedItem = 0;
  uint8_t lastValues[DUMMY_SETTING_COUNT] = {};
  uint8_t lastEditValue = 0;
  bool lastEditing = false;

  bool isFrameUnchanged() const {
    return hasDrawnFrame &&
      selectedItem == lastSelectedItem &&
      values[0] == lastValues[0] &&
      values[1] == lastValues[1] &&
      editValue == lastEditValue &&
      editing == lastEditing;
  }

  void saveDrawnFrame() {
    hasDrawnFrame = true;
    lastSelectedItem = selectedItem;
    lastValues[0] = values[0];
    lastValues[1] = values[1];
    lastEditValue = editValue;
    lastEditing = editing;
  }

  void saveValue() {
    values[selectedItem] = editValue;
    EEPROM.update(EEPROM_BASE_ADDRESS + selectedItem, editValue);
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
