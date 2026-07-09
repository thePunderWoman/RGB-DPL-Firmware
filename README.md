# RGB-DPL Firmware

**Fully addressable RGB LED controller firmware for the Printed-Droid RGB-DPL board.**
Drives DPL, CBI, LDPL and CSL panels for R2-D2 and other Astromech droids using WS2811 / WS2812 LEDs.

Targets the **ESP32-S3 Mini** (WEMOS LOLIN S3 Mini) and is built with **PlatformIO**.

---

## Quick start

1. Install [PlatformIO](https://platformio.org/) (CLI or the VS Code extension)
2. Plug in the ESP32-S3 Mini over USB
3. Build and upload:
   ```sh
   pio run --target upload
   ```
4. Bridge the `Left Door` and `Right Door` headers (or attach door switches) — otherwise some LED sections stay dark
5. Open a serial monitor at `9600` baud, line ending **Newline**:
   ```sh
   pio device monitor
   ```
   and send `BRIGHTNESS 50` → LEDs respond

For full setup, hardware wiring, all commands, animations and troubleshooting, see the user manual:

| Manual | Language |
|--------|----------|
| `RGB-DPL_Manual_EN.pdf` | English |
| `RGB-DPL_Handbuch_DE.pdf` | German |

---

## Looking for the classic variant?

Printed-Droid also offers the **DPL Classic** and **DPL-VU** — the classic boards with a mix of MAX7219 (for DPL/CBI) and WS2812B (for DCBI/LDPL/UAL). They run the AstroCAN BodyLights firmware (by RealNobser) with slash-based commands (`/DP/BR/15`). Simpler build, fixed-color analog LEDs.

Repository: https://github.com/PrintedDroid/DPL-VU_and_DPL-Classic

---

## Hardware

### LED strips

| Strip | LEDs | Pin (ESP32-S3) | Function | On board / external |
|:-----:|:----:|:---------------:|----------|---------------------|
| A | 8 | IO4 | Bottom White (6) + Red Large (2) | DPL board |
| B | 28 | IO5 | VU meter | DPL board |
| C | 24 | IO6 | Blue column (6) + bargraph (18) | DPL board |
| D | 18 | IO7 | TopBlocks — yellow (9) + green (9) | DPL board |
| E | 43 | IO8 | LDPL (Large DataPanel Logics) | external |
| F | 23 | IO9 | D-CBI matrix (20) + status (3) | external |
| G | 36 | IO13 | CSL (Coin Slot Logics) | external |

### Inputs

| Function | Pin (ESP32-S3) |
|----------|:---------------:|
| Left Door switch | IO10 |
| Right Door switch | IO11 |
| Voltage monitor (ADC) | IO12 |

### Voltage monitor

Default voltage divider on the board: **R1 = 100 kΩ**, R2 = 10 kΩ (suitable for 0–~30 V battery measurement).

Default thresholds: red `11.5 V`, yellow `12.0 V`, green `12.5 V`, charge `13.0 V`.

Configurable at runtime:
- `VM <0|1>` — enable/disable monitor
- `VL <RED YELLOW GREEN CHARGE>` — set thresholds in volts
- `RR <R1 R2>` — match software scaling to swapped resistors

---

## Serial commands (overview)

The full list and per-command details are in the manual. Quick reference:

```text
HELP / STATUS / INFO / CONFIG / EXIT
SAVE <1-5>     LOAD <1-5>     DEFAULT <0-5>

BRIGHTNESS <1-100>     SPEED <1-10>     CBISPEED <1-10>
SCHEME <name|0-7>      PERSONALITY <0-4>
SEQUENCE <ON|OFF>      VOLTAGE <ON|OFF>
COLOR <section> <R> <G> <B>

LDPLMODE <0-3>     LLMODE <0-3>     (alias)
CBIMODE <0-6>
CSLMODE <0-7>      CSLSPEED <1-10>     CSLBRIGHTNESS <1-100>
BARGRAPH <SPLIT|CLASSIC>
TOPBLOCKS <0-4>

VM <0|1>     VL <RED YELLOW GREEN CHARGE>     RR <R1 R2>

P0-P4 / S0-S7    Quick commands for personality / scheme
```

---

## Color schemes & personalities

**Color schemes** (`SCHEME <name|0-7>`): CLASSIC, BLUE, PINK, GREEN, CYBERPUNK, FOREST, SUNSET, CUSTOM.

**Personality modes** (`PERSONALITY 0-4`): NORMAL, HAPPY, GRUMPY, EXCITED, SLEEPY — affect speed, hue and behavior globally.

**Profiles:** 5 EEPROM slots (`SAVE 1-5`, `LOAD 1-5`) with checksum validation. Set the boot profile with `DEFAULT <0-5>` (0 disables auto-load).

---

## Build status

Compiles cleanly via PlatformIO for `env:lolin_s3_mini` (`espressif32`, `arduino` framework) — flash `~346k / 1310k`, RAM `~22k / 327k` (plenty of headroom).

## Project structure

```text
RGB-DPL-Firmware/
  README.md                            (this file)
  RGB-DPL_Manual_EN.pdf                (full user manual, English)
  RGB-DPL_Handbuch_DE.pdf              (full user manual, German)
  platformio.ini                       PlatformIO project configuration
  src/
    RGB_DPL-ESP32_S3_Mini_v6.0.ino     main firmware sketch
```

---

## Acknowledgements

- **Hardware & firmware:** Printed-Droid
- **LED control library:** [FastLED](https://github.com/FastLED/FastLED)

Build and wiring are at your own risk.

---

## Support

- **Product pages:** https://www.printed-droid.com
- **Facebook group:** https://www.facebook.com/groups/printeddroid/
- **Issues / documentation feedback:** open an issue in this repository

---

## License

- **Firmware:** © Printed-Droid — all rights reserved
- **Manuals & this documentation:** © Printed-Droid — all rights reserved. No commercial reuse, duplication or modification without explicit consent.
