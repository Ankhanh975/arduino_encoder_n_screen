# Arduino Nano Encoder + OLED ESC Controller

This project is a small Arduino sketch for controlling an electronic speed controller (ESC) from a rotary encoder and a compact OLED display. It is designed for a classic 5 V Arduino Nano (ATmega328P) and uses a 128x32 SSD1306 display to show the current throttle and enable state.

## Features

- Rotary encoder-based throttle control from 0 to 100
- Double-click the button while the fan is off and the display is awake to enter Configure mode. Rotate to select Ramp Rate, Work Out, Demo, or Exit. Click Ramp Rate and rotate to choose a rate from 1 (slowest) to 10 (fastest); click again to save it to EEPROM and return to the menu. The default rate of 5 preserves the original ramp speed. Select Work Out or Demo to edit its duration and start/end throttle values, then select Run; profile settings use defaults again after restart.
- Encoder rotation decoded with pin-change interrupts on Nano pins 2 and 4; skipped intermediate states are inferred from rotation direction, and queued detents are applied before one display refresh
- Short button click toggles the ESC on/off; a long click locks the fan and turns it off
- Unlock requires holding the button while turning the encoder clockwise once; the OLED prompts “HOLD AND TURN TO UNLOCK” without playing an ESC beep
- Bidirectional DShot 300 ESC control using the tested ATmega328P driver on pin D8
- DShot throttle starts at 198 when enabled, then ramps exponentially in both directions at 60 Hz; the default ramp rate reaches full throttle in about 2.1 seconds from the starting command
- OLED dashboard in the existing portrait orientation, showing throttle, ESC temperature, electrical RPM, and a BAT section grouping battery percentage, voltage, current, and estimated electrical power; long values wrap to a second line
- After 60 seconds of inactivity with the fan off, the controller automatically locks and the OLED turns off; the ATmega328P enters idle sleep while locked and wakes on timer or encoder/button interrupts
- DShot startup sequence for safe arming and extended telemetry enablement
- ESC arming runs without blocking encoder/button input; throttle requests are applied after arming completes
- Work Out linearly transitions between configurable start/end throttle values over a configurable duration, then disables the ESC. Duration is adjustable in 10-second increments (10 seconds to 99 minutes 50 seconds); throttle values are adjustable in 2% increments. Defaults are 5 minutes 40 seconds, 25% start, and 50% end. Settings are held only in RAM and reset after restart. Rotate the encoder during the program to shift the whole profile by 2% per detent; the offset keeps the profile within 0–100%. Short- or double-click to cancel and idle the fan, or long-press to cancel and lock.
- Demo runs the same profile behavior with defaults of 15 seconds, 25% start, and 90% end. Its duration is adjustable in 1-second increments; throttle values remain adjustable in 2% increments. Settings are held only in RAM and reset after restart.
- ESC telemetry is requested on runtime DShot frames at 500 Hz and read continuously; the OLED dashboard refreshes at up to 60 fps, while estimated watts are recalculated at 10 Hz
- OLED text is rendered with Adafruit GFX and a small SSD1306 I2C driver; only changed page/column regions are sent to the display
- Current is estimated as electrical power divided by calibrated total pack voltage; it no longer uses ESC current telemetry
- OLED I²C recovery: bounded bus timeouts and OLED address checks trigger bus/display reinitialization and periodic retries without stopping the ESC control loop

## Hardware

The sketch expects the following hardware:

- Classic 5 V Arduino Nano (ATmega328P)
- SSD1306 128x32 I2C OLED display
- Rotary encoder with CLK, DT, and SW pins
- ESC signal connected to D8 (DShot)
- Common 5V/GND power distribution

## Pin mapping

| Function | Pin |
| --- | --- |
| Encoder CLK | 2 |
| Encoder DT | 4 |
| Encoder SW | 5 |
| ESC signal | 8 (DShot) |
| OLED SDA | SDA |
| OLED SCL | SCL |
| OLED GND | GND |
| OLED VCC | 3.3V or 5V depending on module |

The tested DShot driver writes the Port B register directly for its signal on D8 (PB0), so encoder CLK and DT must not use Port B pins. They use Nano pins 2 and 4 on Port D and the Port D pin-change interrupt group (PCINT2); the push button on pin 5 remains polled and debounced in the main loop. DShot output and telemetry capture require a 16 MHz ATmega328P-compatible board.

## Libraries

Install these libraries in the Arduino IDE or PlatformIO environment:

- `Wire`
- `Adafruit_GFX`
- Bundled `BiDirectionalDShot` driver (GPL-3.0-only; see its `LICENSE` file)

## Operation

1. Upload the sketch to the Arduino Nano.
2. Power the ESC and display.
3. Rotate the encoder to adjust the throttle value in 2% steps.
4. Short-click the encoder button to enable/disable throttle output.
5. Long-click to lock the fan; this turns it off. After 60 seconds of inactivity with the fan off, the controller automatically locks and the display sleeps. A button click wakes the display; hold the button and turn the encoder clockwise once to unlock. This increases the stored throttle by one step and leaves the fan off without playing a beep.
6. The OLED displays the throttle setting, enabled state, temperature, and eRPM when unlocked. Battery percentage, voltage, current, and estimated power in watts are grouped under BAT; power is estimated from mechanical RPM.
7. To run Work Out or Demo, double-click while the fan is off, rotate to the desired mode, and click. Rotate through Time, From, To, Run, and Back. Click a value to edit it, rotate to change it, then click again to finish editing. Work Out duration changes in 10-second increments; Demo duration changes in 1-second increments; both modes adjust throttle values in 2% increments. Select Run to start the countdown and throttle profile. Rotate the encoder during the program to offset the entire profile by 2% per detent. The ESC is disabled when the countdown ends. Short- or double-click to cancel and idle the fan, or long-press to stop and lock.

## Notes

- The ESC startup routine sends DShot stop, then requests extended telemetry before normal operation. Runtime throttle and stop frames continue requesting telemetry; eRPM is calculated from the reported electrical period. `DISPLAY_REFRESH_INTERVAL_US` only sets the OLED refresh interval, not the DShot telemetry request rate.
- Fatal ESC startup or throttle-update errors are shown on the OLED; the sketch does not log to Serial.
- The throttle is constrained to a range of 0 to 100 and is only sent to the ESC when enabled.
- Display sleep turns off the OLED after a timeout to reduce burn-in. While locked, the ATmega328P uses idle sleep between loop iterations; the timer keeps button timing active, and encoder/button interrupts wake the CPU promptly. DShot communication is stopped while locked.
- Enabled throttle maps 0–100% to the DShot throttle range of 198–2047, skipping lower values that stall the motor; the first command is 198 and disabled output is DShot stop (0). Actual motor spin-up time depends on the ESC and motor.

## File structure

- `arduino_encoder_n_screen.ino` — main application sketch and DShot driver integration
- `ConfigureController.h` — Configure menu input, EEPROM-backed values, and menu display
- `DisplayController.h` — OLED display initialization and rendering
- `EncoderController.h` — rotary encoder and button input logic
- `EscController.h` — ESC arming, throttle ramping, communication, and telemetry
- `BiDirectionalDShot/` — tested DShot driver source and license

## License

This project is provided as-is for personal and experimental use. If you plan to reuse or extend it, please keep the original attribution and follow the licensing terms of the included libraries.
