# Arduino Nano Encoder + OLED ESC Controller

This project is a small Arduino sketch for controlling an electronic speed controller (ESC) from a rotary encoder and a compact OLED display. It is designed for a classic 5 V Arduino Nano (ATmega328P) and uses a 128x32 SSD1306 display.

## Features

- While enabled, the ESC output alternates between the ramped throttle and a level 2 percentage points lower (4 points when the set throttle is above 50%), clamped at the minimum enabled throttle. At steady state this is the set value and the reduced value. The full cycle defaults to 100 ms, with equal time at each level. SET → PER adjusts the full cycle from 10 to 5000 ms in 10 ms steps, or OFF at 0, and saves it to EEPROM. OFF disables alternation while leaving normal throttle control active. The dashboard continues to show the set throttle.
- Rotary encoder-based throttle control from 0 to 100
- The OLED has three top-level modes: Menu (fan off), Running, and Lock. Startup opens the menu with RUN selected; click RUN to start the fan. A click while running stops the fan and returns to the menu. The menu list scrolls through RUN, WORK OUT, DEMO, SET, and LOCK. Select SET to open the settings subsection; click RAMP and rotate to choose a rate from 1 (slowest) to 10 (fastest), then click again to save it to EEPROM. Select NoLK and click to toggle automatic timeout locking on or off; the setting is saved to EEPROM. Select Work Out or Demo to edit its duration and start/end throttle values, then select Run; profile settings use defaults again after restart.
- Encoder rotation decoded with pin-change interrupts on Nano pins 2 and 4; skipped intermediate states are inferred from rotation direction, and queued detents are applied before one display refresh
- A click starts the fan from RUN or stops it and returns to the menu while running; select LOCK in the menu to turn the fan off and lock the controller
- Unlock requires holding the button while turning the encoder clockwise once; the OLED prompts “HOLD AND TURN TO UNLOCK” without playing an ESC beep
- Bidirectional DShot 300 ESC control using the tested ATmega328P driver on pin D8
- DShot throttle starts at 198 when enabled, then ramps approximately exponentially toward throttle targets at 60 Hz when RPM is at least 7,000: it moves twice as fast when at least 8 throttle points from the target and half as fast within 3 points. Below 7,000 RPM, it retains the base ramp speed. Switching the fan off sends DShot stop (0) immediately without ramping down. At the default ramp rate, the base speed spans full throttle in about 2.1 seconds; adaptive scaling changes the actual time.
- OLED menu while the fan is off, including the calibrated voltage readout, and a running dashboard in the existing portrait orientation showing throttle, ESC temperature, electrical RPM, and a BAT section grouping battery percentage, voltage, current, and estimated electrical power; long values wrap to a second line
- After 60 seconds of inactivity with the fan off, the controller automatically locks and the OLED turns off unless the EEPROM-backed `NoLK` setting is enabled; the ATmega328P enters idle sleep while locked and wakes on timer or encoder/button interrupts
- DShot startup sequence for safe arming and extended telemetry enablement
- ESC arming runs without blocking encoder/button input; throttle requests are applied after arming completes
- Work Out linearly transitions between configurable start/end throttle values over a configurable duration, then disables the ESC. Duration is adjustable in 10-second increments (10 seconds to 99 minutes 50 seconds); throttle values are adjustable in 2% increments. Defaults are 7 minutes, 25% start, and 50% end. Settings are held only in RAM and reset after restart. Rotate the encoder during the program to shift the whole profile by 2% per detent; the offset keeps the profile within 0–100%. Click to cancel and idle the fan.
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
3. On startup, the menu is displayed with RUN selected. Click to start the fan.
4. While running, rotate the encoder to adjust the throttle value in 2% steps. Click to stop and return to the menu.
5. Select LOCK in the menu to lock the fan; this turns it off. After 60 seconds of inactivity with the fan off, the controller automatically locks and the display sleeps unless NoLK is enabled in SET. A button click wakes the display; hold the button and turn the encoder clockwise once to unlock. This increases the stored throttle by one step and leaves the fan off without playing a beep.
6. The running dashboard displays throttle, temperature, and eRPM. Battery percentage, voltage, current, and estimated power in watts are grouped under BAT; power is estimated from mechanical RPM. The off-state menu replaces the dashboard.
7. To adjust the ramp rate, select SET from the menu, click RAMP, rotate to choose a rate from 1 to 10, and click to save. To run Work Out or Demo, select the desired item from the menu and click. The submenu opens with Run selected on the second row, after Time. Rotate through Time, Run, From, To, and Back. Click a value to edit it, rotate to change it, then click again to finish editing. Work Out duration changes in 10-second increments; Demo duration changes in 1-second increments; both modes adjust throttle values in 2% increments. Select Run to start the countdown and throttle profile. Rotate the encoder during the program to offset the entire profile by 2% per detent. The ESC is disabled and the menu returns when the countdown ends. Click to cancel and return to the menu.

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
