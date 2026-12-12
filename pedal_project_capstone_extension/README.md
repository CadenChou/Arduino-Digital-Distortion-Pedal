# Unified Arduino guitar pedal — 5 modes

This merges the provided button-controlled clean/distortion/fuzz/delay sketch into
`pedal_osc`, retaining the ZIP project's timer-driven audio, reverb, Wi-Fi OSC,
Max controller, EEPROM presets, and host tests.

## Flash

1. Open `pedal_osc/pedal_osc.ino` in Arduino IDE (the entire `pedal_osc/` folder
   must stay together; `.cpp` and `.h` files are required).
2. Select **Arduino Uno R4 WiFi** and upload. The sketch uses core-provided
   `FspTimer`, `WiFiS3`, `WiFiUdp`, `EEPROM`, and `WDT` headers.
3. Wiring: **A1** buffered, biased guitar input; **A0** to existing DAC output
   filter and amplifier; momentary push button **D2 to GND** with INPUT_PULLUP.
4. Press D2 to cycle: **Clean → Light → Heavy → Fuzz → Delay → Clean**.
   A valid press must be 200 ms after the previous accepted press. The
   first press during the first 200 ms after boot may be ignored.

## Effects

| Mode | Effect |
| ---- | ------ |
| 0 | Clean |
| 1 | Light distortion: gain 4, clip ±900 |
| 2 | Heavy distortion: gain 8, clip ±600 |
| 3 | Fuzz: drive 50, asymmetric tanh limits +700/−500, level 0.8 |
| 4 | Delay: 600 ms at 12 kHz, mix 0.35, feedback **0.4** |

The delay buffer takes **16 KiB RAM**. The current mode-switching logic
re-primes delay history on entering delay without clearing 16 KiB inside the
interrupt. Delay bypasses the noise gate so echoes can decay naturally;
the digital low-pass and optionally enabled reverb still apply.

## Controls

The uploaded project additionally supports serial control at 115200 baud:

- `m` — advance mode
- `dump` — list settings
- `/pedal/mode 4` — select delay explicitly
- `/pedal/mode 0` — clean
- `save 0` / `load 0` — EEPROM presets

The included `max/pedal_control.maxpat` mode menu now includes **Delay**.
The TouchOSC layouts were not redesigned; their four direct-mode selectors
still expose clean/light/heavy/fuzz, but the physical button and desktop Max
mode menu reach the fifth mode.

## Build/test status

`cd tests && make run` runs host C++ unit tests with sanitizers. All tests
passed during preparation of this merge. **Not compiled against Arduino
board headers or run on physical Uno R4 hardware** in this environment.
Check real-time ISR timing, 16 KiB delay memory alongside the network stack,
and audio output levels on the board before relying on live performance.

## Changes compared with source ZIP

- Added fifth button/OSC mode for delay while retaining existing reverb.
- Added delay in `dsp.h`, with feedback = 0.4 (the pasted sketch declared
  feedback but accidentally stored input + 1.0 × delayed).
- Delay state is re-primed on mode changes safely in the audio ISR.
- Expanded OSC mode validation and Max desktop selector to 0–4.
- Added host tests for 5-mode wrap, echo timing, feedback, and stale state.
- Fixed a stray brace in the uploaded `osc.cpp` that prevented compilation.
- No additional physical circuitry or LED is required.
