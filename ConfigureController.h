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
    const int step = editing ? detents * 2 : -detents;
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

  bool click() {
    if (!isActive) {
      return false;
    }

    if (editing) {
      saveValue();
      editing = false;
    } else if (selectedItem == EXIT_ITEM) {
      leave();
    } else if (selectedItem == WORK_OUT_ITEM) {
      leave();
      return true;
    } else {
      editValue = values[selectedItem];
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
    if (editing) {
      drawCenteredText("EDIT", 6);
      drawCenteredText("DUMMY", 26);
      drawCenteredText(selectedItem == 0 ? "ROW 1" : "ROW 2", 38);
      drawCenteredText("VALUE", 62);

      char valueAndMaximum[6];
      snprintf(
        valueAndMaximum,
        sizeof(valueAndMaximum),
        "%u/10",
        static_cast<unsigned int>(editValue)
      );
      drawCenteredText(valueAndMaximum, 74);
    } else {
      drawCenteredText("MENU", 6);
      drawCenteredText("ROW 1", 28);
      char firstValue[5];
      snprintf(
        firstValue,
        sizeof(firstValue),
        "%c%u",
        selectedItem == 0 ? '>' : ' ',
        static_cast<unsigned int>(values[0])
      );
      drawCenteredText(firstValue, 40);

      drawCenteredText("ROW 2", 62);
      char secondValue[5];
      snprintf(
        secondValue,
        sizeof(secondValue),
        "%c%u",
        selectedItem == 1 ? '>' : ' ',
        static_cast<unsigned int>(values[1])
      );
      drawCenteredText(secondValue, 74);
      drawCenteredText(
        selectedItem == WORK_OUT_ITEM ? ">WORK" : " WORK",
        90
      );
      drawCenteredText("OUT", 98);
      drawCenteredText(selectedItem == EXIT_ITEM ? ">EXIT" : "EXIT", 114);
    }

    if (!display.display()) {
      return false;
    }

    saveDrawnFrame();
    return true;
  }

private:
  static const uint8_t DUMMY_SETTING_COUNT = 2;
  static const uint8_t WORK_OUT_ITEM = DUMMY_SETTING_COUNT;
  static const uint8_t EXIT_ITEM = WORK_OUT_ITEM + 1;
  static const uint8_t MENU_ITEM_COUNT = EXIT_ITEM + 1;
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
