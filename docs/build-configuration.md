# Build and hardware configuration

TT Control targets RP2040 and RP2350 boards using the Earle Philhower Arduino-Pico core. RP2350 is the primary architecture, and the Pimoroni PicoPlus2 is the primary board. Raspberry Pi Pico and Pico W remain supported as RP2040 compatibility targets. RP2350 builds still use the RP2350 clock, resources, and hardware-specific features.

## Resources

- [RP2350 datasheet](https://datasheets.raspberrypi.com/rp2350/rp2350-datasheet.pdf)
- [RP2040 datasheet](https://datasheets.raspberrypi.com/rp2040/rp2040-datasheet.pdf)
- [Pimoroni PicoPlus2](https://shop.pimoroni.com/products/pimoroni-pico-plus-2)
- [Raspberry Pi Pico 2](https://www.raspberrypi.com/products/raspberry-pi-pico-2/)
- [Earle Philhower Arduino-Pico core](https://github.com/earlephilhower/arduino-pico)
- [Arduino CLI documentation](https://arduino.github.io/arduino-cli/)
- [Adafruit SSD1306](https://github.com/adafruit/Adafruit_SSD1306)
- [Adafruit SH110X](https://github.com/adafruit/Adafruit_SH110x)
- [Adafruit SSD1327](https://github.com/adafruit/Adafruit_SSD1327)
- [Adafruit ST7735 and ST7789](https://github.com/adafruit/Adafruit-ST7735-Library)
- [Adafruit GFX](https://github.com/adafruit/Adafruit-GFX-Library)
- [Adafruit BusIO](https://github.com/adafruit/Adafruit_BusIO)
- [ArduinoJson](https://arduinojson.org/)

## Requirements

- Arduino-Pico `rp2040:rp2040` core.
- Adafruit GFX.
- Adafruit BusIO.
- Adafruit SSD1306 for the default display.
- Adafruit SH110X, SSD1327, or ST7735/ST7789 when the corresponding optional display is selected.
- ArduinoJson.
- Arduino-Pico `WiFi`, `WebServer`, and `DNSServer` for Wi-Fi builds.

The default display is a 128x64 SSD1306 on I2C0 at address `0x3C`. SH1106, SH1107, SSD1327, ST7735, ST7789, native layouts, software and hardware SPI, and wiring profiles with stated button conflicts are documented in [Display architecture and hardware](display.md). Managed SPI reserves the optional speed and standby button pins; invalid feature combinations fail at compile time.

## Build targets

Pimoroni PicoPlus2 without Wi-Fi, using the recommended 8MB LittleFS partition:

```sh
arduino-cli compile --fqbn rp2040:rp2040:pimoroni_pico_plus_2:flash=16777216_8388608 .
```

The RP2350 RISC-V architecture option is also supported:

```sh
arduino-cli compile --fqbn rp2040:rp2040:pimoroni_pico_plus_2:flash=16777216_8388608,arch=riscv .
```

The persisted motor-settings layout uses explicit one-byte stored enum values and four-byte member alignment, so ARM and RISC-V firmware read the same schema-12 files.

The default build uses `OUTPUT_STAGE_3PWM_BRIDGE`. To compile the linear backend without editing `config.h`:

```sh
arduino-cli compile --fqbn rp2040:rp2040:pimoroni_pico_plus_2 \
  --build-property 'compiler.cpp.extra_flags=-DOUTPUT_STAGE_TYPE=0' .
```

Pimoroni PicoPlus2W with an 8MB LittleFS partition:

```sh
arduino-cli compile --fqbn rp2040:rp2040:pimoroni_pico_plus_2w:flash=16777216_8388608 .
```

Raspberry Pi Pico 2 W with a 1MB LittleFS partition:

```sh
arduino-cli compile --fqbn rp2040:rp2040:rpipico2w:flash=4194304_1048576 .
```

Raspberry Pi Pico or Pico W (RP2040) with a 1MB LittleFS partition:

```sh
arduino-cli compile --fqbn rp2040:rp2040:rpipico:flash=2097152_1048576 .
arduino-cli compile --fqbn rp2040:rp2040:rpipicow:flash=2097152_1048576 .
```

Select a `flash=...` FQBN option above to create LittleFS. A `no FS` build compiles, but it cannot store settings, presets, network configuration, or the error log.

Optional non-network paths can be checked together:

```sh
arduino-cli compile --fqbn rp2040:rp2040:pimoroni_pico_plus_2 \
  --build-property 'compiler.cpp.extra_flags=-DOUTPUT_STAGE_TYPE=0 -DCLOSED_LOOP_SPEED_ENABLE=1 -DAMP_MONITOR_ENABLE=1 -DPITCH_CONTROL_ENABLE=1 -DSTANDBY_BUTTON_ENABLE=1 -DSPEED_BUTTON_ENABLE=1 -DSTART_STOP_BUTTON_ENABLE=1 -DENABLE_4_CHANNEL_SUPPORT=1' .
```

Build `ENABLE_DPDT_RELAYS=1` separately because DPDT and four-channel support are incompatible. Network support requires a Wi-Fi board target which defines `PICO_CYW43_SUPPORTED`.

## Pin assignments

| GP | Bridge build | Linear build | Other use |
| :--- | :--- | :--- | :--- |
| 0 | PWM A / IN1 | PWM phase A | |
| 1 | PWM B / IN2 | PWM phase B | |
| 2 | PWM C / IN3 | PWM phase C | |
| 3 | Optional bridge reset | PWM phase D | Reset is bridge-only; phase D is linear four-channel only. |
| 4 | I2C0 SDA | I2C0 SDA | I2C display SDA, or software-SPI SCK. |
| 5 | I2C0 SCL | I2C0 SCL | I2C display SCL, or software-SPI MOSI. |
| 6 | Speed sensor A | Speed sensor A | Optional pulse or quadrature input. |
| 7 | Speed sensor B | Speed sensor B | Optional quadrature input. |
| 8 | nFAULT | Unused | Active-low by default. |
| 9 | Start/stop button | Start/stop button | Optional; full-control SPI uses it for backlight PWM. |
| 10 | Main encoder CLK | Main encoder CLK | |
| 11 | Main encoder DT | Main encoder DT | |
| 12 | Main encoder switch | Main encoder switch | |
| 13 | Pitch encoder CLK | Pitch encoder CLK | Optional. |
| 14 | Pitch encoder DT | Pitch encoder DT | Optional. |
| 15 | Pitch encoder switch | Pitch encoder switch | Optional. |
| 16 | Shared bridge enable | Standby relay | |
| 17 | Optional EN1 | Phase A mute or DPDT 1 | |
| 18 | Optional EN2 | Phase B mute or DPDT 2 | |
| 19 | Optional EN3 | Phase C mute | |
| 20 | Optional bridge sleep | Phase D mute | Sleep is bridge-only; phase D mute is linear four-channel only. |
| 21 | Standby button | Standby button | Optional; managed SPI uses it for backlight PWM, full-control SPI for reset. |
| 22 | Speed button | Speed button | Optional; managed/full-control SPI uses it for display CS. |
| 26 | Amplifier temperature | Amplifier temperature | Optional analogue input. |
| 27 | Amplifier thermal OK | Amplifier thermal OK | Optional active-high healthy input. |
| 28 | Display D/C | Display D/C | Used only by an SPI display; otherwise spare. |

Pin assignments describe the default configuration. SPI displays default to the managed profile: CS on GP22, reset following board reset, and backlight PWM on GP21. The minimal profile restores the speed and standby button pins when the chosen module permits tied CS, shared reset, and fixed backlight; see the [display pin-budget analysis](display.md#spi-wiring-and-the-standard-pico-pin-budget). Check [Output configuration](output-configuration.md) before wiring a power stage. Changing a pin can energise the wrong bridge input or relay.

## Main compile-time options

| Name | Default | Purpose |
| :--- | :--- | :--- |
| `OUTPUT_STAGE_TYPE` | `OUTPUT_STAGE_3PWM_BRIDGE` | Selects bridge or linear output semantics. |
| `PWM_CARRIER_FREQUENCY_HZ` | `50000.0f` | PWM carrier target; supported range is 20-100kHz. |
| `LUT_MAX_SIZE` | `16384` | Maximum sine lookup-table size. Must be a power of two. |
| `MIN_OUTPUT_FREQUENCY_HZ` | `10.0f` | Lowest accepted generated frequency. |
| `MAX_OUTPUT_FREQUENCY_HZ` | `1500.0f` | Highest accepted generated frequency. |
| `SERIAL_MONITOR_ENABLE` | `1` | Builds the Serial Monitor interface. |
| `DUPLICATE_DISPLAY_TO_SERIAL` | `0` | Mirrors logical display text when `SERIAL_MONITOR_ENABLE` is also enabled. |
| `DISPLAY_DRIVER` | `DISPLAY_DRIVER_SSD1306` | Selects SSD1306, SH1106, SH1107, SSD1327, ST7735, ST7789, or headless output. |
| `DISPLAY_TRANSPORT` | Driver-dependent | Uses I2C by default for OLEDs and software SPI for TFTs. |
| `ENABLE_STANDBY` | `1` | Builds standby behaviour and controls. |
| `ENABLE_MUTE_RELAYS` | Linear `1`; bridge `0` | Builds downstream amplifier mute relays. Bridge builds reject `1`. |
| `ENABLE_DPDT_RELAYS` | `0` | Uses two DPDT relays instead of four SPST relays. |
| `ENABLE_4_CHANNEL_SUPPORT` | `0` | Adds the fourth linear waveform channel and related tuning. |
| `AMP_MONITOR_ENABLE` | `0` | Builds amplifier temperature and thermal-cut-out monitoring. |
| `CLOSED_LOOP_SPEED_ENABLE` | `0` | Builds pulse or quadrature speed feedback. |
| `CLOSED_LOOP_TREND_SIZE` | `24` | Number of recent closed-loop samples, from 1-64. |
| `PITCH_CONTROL_ENABLE` | `0` | Builds the secondary pitch encoder. |
| `STANDBY_BUTTON_ENABLE` | `0` | Builds the discrete standby button. |
| `SPEED_BUTTON_ENABLE` | `0` | Builds the discrete speed button. |
| `START_STOP_BUTTON_ENABLE` | `0` | Builds the discrete start/stop button. |
| `NETWORK_ENABLE` | Automatic | Enabled by default only on a Wi-Fi-capable board target. |
| `MAX_PRESET_SLOTS` | `5` | Fixed preset-slot count; other values are rejected at compile time. |

## Bridge interface options

See [Output configuration](output-configuration.md) for the electrical and sequencing notes.

| Name | Default | Purpose |
| :--- | :--- | :--- |
| `POWER_STAGE_SHARED_ENABLE` | `1` | Uses the shared enable on GP16. |
| `POWER_STAGE_ENABLE_ACTIVE_HIGH` | `1` | Shared-enable polarity. |
| `POWER_STAGE_FAULT_ENABLE` | `1` | Uses the fault input on GP8. |
| `POWER_STAGE_FAULT_ACTIVE_LOW` | `1` | Fault-input polarity. |
| `POWER_STAGE_PHASE_ENABLES` | `0` | Uses EN1, EN2, and EN3 on GP17-GP19. |
| `POWER_STAGE_PHASE_ENABLE_ACTIVE_HIGH` | `1` | Per-phase-enable polarity. |
| `POWER_STAGE_SLEEP_ENABLE` | `0` | Uses the optional sleep signal on GP20. |
| `POWER_STAGE_SLEEP_ACTIVE_HIGH` | `1` | Sleep signal operating polarity. |
| `POWER_STAGE_RESET_ENABLE` | `0` | Uses the optional reset signal on GP3. |
| `POWER_STAGE_RESET_ACTIVE_HIGH` | `0` | Reset assertion polarity. |
| `POWER_STAGE_ENABLE_FAULT_SHARED_OPEN_DRAIN` | `0` | Uses the supported shared open-drain enable/fault arrangement. |
| `POWER_STAGE_RESET_PULSE_MS` | `2` | Reset pulse duration. |
| `POWER_STAGE_PHASE_ENABLE_DELAY_MS` | `1` | Delay after enabling phase legs. |
| `POWER_STAGE_WAKE_DELAY_MS` | `2` | Delay after waking the stage. |
| `POWER_STAGE_NEUTRAL_BUFFER_COUNT` | `2` | Complete neutral DMA buffers required before enable. |

At least one bridge hardware-disable path is required: shared enable, phase enables, or sleep. Compile-time checks reject missing interlocks, conflicting pins, bridge mute relays, and bridge four-channel output.

## Network defaults

| Name | Default | Purpose |
| :--- | :--- | :--- |
| `NETWORK_CONFIG_VERSION` | `5` | Version of the separate network settings file. |
| `NETWORK_DEFAULT_HOSTNAME` | `"ttcontrol"` | mDNS and DHCP hostname. |
| `NETWORK_DEFAULT_AP_SSID` | `"TTControl-Setup"` | Setup access point name. |
| `NETWORK_DEFAULT_AP_PASSWORD` | Empty | Empty creates an open, setup-only access point. |
| `NETWORK_DEFAULT_AP_CHANNEL` | `6` | Setup access point channel. |
| `NETWORK_DEFAULT_WEB_PIN` | `"1234"` | Initial shared PIN. Change it before using the device on a shared network. |
| `NETWORK_WEB_PIN_MAX` | `8` | Maximum PIN length; the minimum accepted length is four characters. |

See [Web interface](web-interface.md) for setup-mode restrictions and credential handling.

## Storage and thermal constants

| Name | Default | Purpose |
| :--- | :--- | :--- |
| `SETTINGS_SCHEMA_VERSION` | `12` | Current binary motor-settings schema. |
| `SETTINGS_FILE_FORMAT_VERSION` | `1` | Settings wrapper format. |
| `AMP_TEMP_WARN_C` | `65.0f` | Factory amplifier warning temperature. |
| `AMP_TEMP_SHUTDOWN_C` | `75.0f` | Factory amplifier shutdown temperature. |
| `AMP_TEMP_MIN_C` | `30.0f` | Lowest accepted threshold. |
| `AMP_TEMP_MAX_C` | `120.0f` | Highest accepted threshold. |
| `AMP_TEMP_MIN_SHUTDOWN_MARGIN_C` | `1.0f` | Minimum separation between warning and shutdown. |
| `AMP_TEMP_WARN_HYSTERESIS_C` | `5.0f` | Drop required to re-arm the warning. |

When amplifier monitoring is compiled, GP26 reads a TMP36-style analogue sensor every 500 ms and GP27 reads the thermal chain on the same interval. A low thermal-OK input or an over-temperature reading performs a critical stop when detected and latches the interlock until reboot.

LittleFS capacity is selected through the board FQBN, not `config.h`. The examples above use 8MB on PicoPlus2 and 1MB on Pico/Pico 2 boards.

## Firmware architecture

Core 0 runs the display, input handling, Serial Monitor, network server, settings, relay handling, and motor state machine. Core 1 services waveform buffers. DMA and hardware PWM generate the carrier independently of UI load. Physical display transfer is frame-capped and placed after motor and service work near the end of the Core 0 loop.

Core 0 monitors the Core 1 heartbeat and DMA buffer age. A stalled waveform path records `ERR_WAVEFORM_HEALTH`, performs the critical stop path, and allows the watchdog to reset the controller if Core 1 remains unhealthy.

Critical errors disable waveform output and the compiled hardware interlocks. Start and relay-test paths remain blocked until the intended reboot recovery.

## Related documentation

- [Features](features.md)
- [Display architecture and hardware](display.md)
- [Output configuration](output-configuration.md)
- [Settings and presets](settings-and-presets.md)
- [Web interface](web-interface.md)

## Licence

Commercial use or reproduction is prohibited without written permission and contractual agreement. External libraries remain governed by their own licences. Publication of this repository does not grant rights beyond those notices; contact the author before reuse.

TT Control is open-source software, licensed under the GNU General Public License, version 3 (`GPL-3.0-only`). See [LICENSE](LICENSE) for the full terms.

## Support

If you found TT Control useful and you’d like to support my work, you can [make a donation](https://www.paypal.com/donate/?hosted_button_id=WMLX4PLED9PRE). There’s no pressure or hard sell. TT Control is and always will be open source and you are free to use it as you wish, with the exception of commercial use without prior written permission. I welcome code contributions.

[Back to the project README](../readme.md)
