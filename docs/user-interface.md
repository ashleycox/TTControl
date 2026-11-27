# User interface

TT Control uses a one-bit display canvas and a rotary encoder. The default physical panel is a 128x64 SSD1306 OLED. SH1106, SH1107, SSD1327, ST7735, ST7789 and headless builds use the same interface through the [display layer](display.md). The UI draws at the configured logical dimensions. Each build omits menu entries which do not apply to its hardware instead of showing them greyed out.

## Basic operation

| Action | Control | Notes |
| :--- | :--- | :--- |
| Wake from standby | Short press | |
| Start or stop the motor | Short press | A running motor stops on release without waiting for the double-press window. |
| Change speed | Turn | Cycles through the enabled speeds. |
| Change dashboard view | Press and turn | Releasing the button after turning leaves the motor state as it was. |
| Open the menu | Double press | Available while the motor is stopped or in standby. |
| Enter standby | Hold on the dashboard | |
| Go back | Hold in a submenu | |
| Cancel menu edits | Hold in the Main menu | Reloads saved settings or restores the values from menu entry in Safe Mode. |
| Save and exit | Very long hold in the menu | Saves all pending changes. |

With the optional pitch encoder fitted, turning it adjusts the highlighted value without entering edit mode. In edit mode the primary encoder makes fine adjustments and the pitch encoder makes coarse adjustments.

## Display layouts

| Layout | Default panels | Menu rows | Display details |
| :--- | :--- | ---: | :--- |
| Compact | SSD1306/SH1106 128x64 | 5 | Single-height body text, compact status header and compact diagnostic plots. |
| Medium | SH1107/SSD1327 128x128; rotated ST7735 160x128 | 8 | Card layout for runtime and health data, labelled RPM and a larger XY plot. |
| Large | ST7789 240x240 | 10 | Double-height body text, larger controls and modals, and full-width diagnostic plots. |

All layouts share the same menu tree and safety behaviour. The compact layout is selected at 72 pixels high or less. The large layout requires at least 200x160 pixels. Other supported sizes use the medium layout. The physical backend scales the frame only when the configured logical and physical dimensions differ, as described in [Display architecture and hardware](display.md).

## Dashboard views

- **Standard:** Target or measured speed, motor state, frequency, pitch or ramp deviation, and start or braking progress. Closed-loop builds use measured RPM when the signal is valid and show the lock icon only for a real feedback lock.
- **Stats:** Session and total runtime.
- **Dim:** A low-brightness speed display.
- **Scope:** A Lissajous display using phase A and phase B waveform samples.
- **CPU:** Core 0 and Core 1 utilisation.
- **Memory:** Heap and optional PSRAM use.
- **Flash:** Sketch and LittleFS use.

Stats, CPU, Memory, and Flash can be removed from the dashboard cycle in the Display menu. Standard, Dim, and Scope remain available.

## Output-backend menu differences

| Menu item | 3PWM bridge mode | Linear PWM mode |
| :--- | :--- | :--- |
| **Phase D / Gain D** | Unavailable; bridge output uses phases A-C. | Shown only when four-channel support is compiled and four active phases are selected. |
| **Regen safe** | Shown under **Output > Transitions**. It permits active braking only when the DC bus can absorb regenerated energy safely. | Omitted; the setting does not control linear-output braking. |
| **Driver status** | Shows bridge lifecycle, start, and fault information. | Omitted and replaced by **Output status**. |
| **Output status** | Omitted and replaced by **Driver status**. | Shows waveform DMA and sample-rate information. |
| **Rly: ActHi**, **Rly: Stby**, **Rly: S/S**, **Rly: Delay** | Omitted. External mute relays are not supported. Optional phase-enable pins follow the selected active phase count automatically. | Shown only when the corresponding standby or mute-relay hardware is compiled. |
| **Relay test** | Omitted. | Shown when at least one standby or mute-relay output is compiled. |
| **Auto stby / Auto boot** | Shown when standby support is compiled. Standby logically disables the bridge driver. | Shown when standby support is compiled. The standby relay is controlled as part of the transition. |

## Main menu

- **Exit Safe Mode:** Visible only in Safe Mode. Reboots and attempts a normal settings load.
- **Edit speed: [33/45/78]:** Selects the speed context used by the tuning pages.
- **Speed tuning:** Frequency, limits, and filters for the selected speed.
- **Output:** Motor layout, phase and gain trim, transition limits, sweep tool, and output status.
- **Motor control:** Startup, amplitude, ramping, and braking.
- **Power control:** Standby and hardware-appropriate relay controls.
- **Display:** Brightness, sleep, screensaver, dashboard, and error display settings.
- **System:** Input direction, pitch, 78 RPM, optional amplifier limits, UI lock, logs, runtime reset, boot speed, and factory reset.
- **Closed loop:** Visible only when `CLOSED_LOOP_SPEED_ENABLE` is `1`.
- **Network:** Visible only on Wi-Fi builds.
- **Presets:** Load, save, rename, and clear presets.
- **Save & exit:** Saves changes and returns to the dashboard.
- **Cancel:** Restores the saved settings. If the reload fails, the menu stays open and reports the error. In Safe Mode, it restores the settings from menu entry.

## Speed tuning

- **Frequency:** Nominal frequency in Hz.
- **Min freq / Max freq:** Limits used by pitch control.
- **Filt type:** None, IIR, or FIR filtering.
- **IIR alpha:** IIR smoothing factor.
- **FIR prof:** Gentle, Medium, or Aggressive FIR profile.

## Output

- **Motor layout:** **Topology** selects Custom, Twin Sync, or 3-Phase; **Phases** selects the active output count; **Reset tune** loads the topology defaults into the edit buffer.
- **Phase trim:** **Phase A**, **Phase B**, **Phase C**, and optional **Phase D** edit the per-speed raw offsets. Only active channels are shown. Phase D is unavailable in bridge mode and requires four-channel support in linear mode.
- **Gain trim:** **Gain A %**, **Gain B %**, **Gain C %**, and optional **Gain D %** set per-speed balance from 50-150%. Only active channels are shown.
- **Transitions:** **Phase slew** is in degrees/s and **Gain slew** is in percent/s. Zero applies changes immediately. **Regen safe** appears only in bridge mode.
- **Sweep tool:** Opens **Output sweep**. **Parameter** selects symmetric phase, an active phase, or an active gain; **Minimum**, **Maximum**, and **Speed/s** define the sweep; **Start sweep** begins it. Press to lock and save the current point.
- **Driver status / Output status:** Shows bridge or waveform diagnostics for the compiled backend.

## Motor control

### Startup

- **Soft start:** Amplitude ramp duration from 0.0s to 10.0s.
- **Kick mult:** Startup kick multiplier.
- **Kick dur:** Startup kick duration. Shown when the multiplier is greater than 1.
- **Kick ramp:** Ramp-down from the startup kick. Shown when the multiplier is greater than 1.

### Amplitude

- **Red. Amp %:** Reduced running amplitude from 10-100%.
- **Amp delay:** Delay before reduced amplitude is applied.
- **V/f blend%:** Mix between the normal drive amplitude and the V/f scale; zero disables it.
- **V/f low Hz / V/f low%:** Low-frequency point and amplitude scale.
- **V/f mid Hz / V/f mid%:** Mid-frequency point and amplitude scale.
- **V/f base Hz:** Frequency at which the curve reaches 100%.
- **Max amp %:** Global maximum amplitude.
- **Gain A-D %:** Per-speed output balance. Only active and compiled channels are shown.

The curve remains at 100% above its base frequency and follows the absolute commanded frequency in either drive direction.

### Ramping

- **Ramp type:** Linear or S-curve frequency ramp.
- **SS curve:** Linear, logarithmic, or exponential soft-start profile. Shown for the linear ramp type.
- **Smooth sw:** Enables smooth changes between speeds.
- **Sw ramp:** Speed-change ramp duration.
- **Auto start:** Starts the motor after boot or wake.

### Braking

- **Brake mode:** Off, Pulse, Ramp, or SoftStop.
- **Brake dur:** Braking duration.
- **Brk pulse:** Pulse gap in Pulse mode.
- **Brk startF / Brk stopF:** Frequency range used by Ramp mode.
- **Brk cutoff:** Power cut-off frequency used by SoftStop.
- **Brake tune:** Guided brake setup with explicit start, stop, and save actions.

**Brake tune** repeats the mode-specific **Duration**, **Pulse gap**, **Start Hz**, **Stop Hz**, or **Cutoff Hz** setting as appropriate. **Start motor** begins a test run, **Brake stop** applies the selected stop, and **Save brake** persists the result.

While the motor is in Stopping, local menu edits are frozen and menu entry is blocked. Editing resumes only after the configured braking sequence has completed.

## Power control

- **Rly: ActHi:** Relay polarity. Linear mode only; shown when standby or mute-relay hardware is compiled.
- **Rly: Stby:** Mutes the outputs in standby. Linear mode only; shown when `ENABLE_MUTE_RELAYS` and `ENABLE_STANDBY` are enabled.
- **Rly: S/S:** Unmutes on start and mutes on stop. Linear mode only; shown when `ENABLE_MUTE_RELAYS` is enabled.
- **Rly: Delay:** Mute-relay power-on delay. Linear mode only; shown when `ENABLE_MUTE_RELAYS` is enabled.
- **Auto stby:** Automatic standby delay. Shown in either backend when `ENABLE_STANDBY` is enabled.
- **Auto boot:** Bypasses standby at boot. Shown in either backend when `ENABLE_STANDBY` is enabled.
- **Relay test:** Turns waveform output off and activates one linear relay stage at a time. It is omitted in bridge mode and when no linear relay output is compiled, and will not run while the motor is moving.

Within **Relay test**, **Output** selects the active stage, **All off** de-energises every stage, and **Exit test** restores normal relay handling.

## Display

- **Brightness:** OLED contrast or a configured TFT backlight level from 0-255. A TFT with a fixed backlight ignores brightness changes.
- **Sleep dly:** Display sleep delay.
- **Scrn saver:** Enables the standby screensaver.
- **Saver mode:** Bounce, Matrix, or Lissajous.
- **Auto dim:** Delay before the running display dims.
- **Show runtime:** Controls availability of the Stats dashboard page.
- **Show CPU / Show memory / Show flash:** Controls availability of the corresponding dashboard pages.
- **Err display / Err dur:** Controls on-screen error messages and their duration.

## System

- **Ver:** Firmware version.
- **Rev encoder:** Reverses the primary encoder direction.
- **Pitch step / Pitch reset:** Pitch adjustment step and reset-on-stop behaviour.
- **Enable 78:** Makes 78 RPM available.
- **Amp warn C / Amp shut C:** Amplifier warning and shutdown temperatures when `AMP_MONITOR_ENABLE` is enabled.
- **Boot speed:** 33, 45, 78, or the last selected speed.
- **UI lock:** **PIN** edits the shared value; **Save PIN**, **Enable lock**, **Disable lock**, and **Lock now** perform the named actions. When locked, the **UI locked** page accepts the PIN before menu entry.
- **Error log:** Opens the stored errors and the **Clear log** action.
- **Reset runtime:** Resets the total runtime after confirmation.
- **Factory reset:** Restores factory settings after confirmation.

Amplifier monitoring runs automatically when compiled. Warning and shutdown events appear in the error log, Serial Monitor, and web status.

## Closed loop

This menu is shown only when `CLOSED_LOOP_SPEED_ENABLE` is `1`. See [Closed-loop control](closed-loop-control.md) for the operating and tuning notes.

### Control

- **Target:** Speed context currently being edited.
- **Enable:** Enables or disables feedback.
- **Control:** Monitor or Correct mode.
- **Target RPM:** Per-speed target.
- **Update ms:** Controller update interval.
- **Filter A:** RPM filter alpha.
- **Apply:** Reconfigures feedback without leaving the menu.

### Sensor

- **Sensor:** Pulse tachometer or quadrature.
- **Counts/Rev:** Counts per platter revolution after decoding.
- **Pulse edge:** Rising, falling, or change counting in pulse mode.
- **Quad decode:** x1, x2, or x4 quadrature decoding.
- **Reverse dir:** Reverses the interpreted quadrature direction.
- **Dir fault:** Ignore, warn, or stop on reverse motion.
- **Debounce us:** Minimum accepted interval between transitions.
- **Timeout ms:** Time without a valid count before the signal is considered lost.

### Engage

- **Engage ms:** Delay after stable running before correction starts.
- **Req signal:** Requires a valid sensor signal before correction starts.
- **Req near:** Requires measured RPM near the target before correction starts.
- **Eng tol:** RPM tolerance used by near-target engagement.

### Tuning

- **Dead RPM:** Controller deadband.
- **Lock tol / Lock ms:** Tolerance and duration used to declare speed lock.
- **Kp / Ki / Kd:** PID gains.
- **I Lim Hz:** Integral contribution limit.
- **Corr Hz:** Total correction limit.
- **Slew Hz/s:** Correction slew limit.
- **Ramp CL:** Disables correction during a smooth speed change or tracks the live ramp target.
- **Ramp Kp / Ramp lim:** Gain and limit used while tracking the ramp target.
- **Pitch mode:** Fixed target or Follow current pitch.
- **Pitch slew / Pitch reset:** Target slew and controller-reset threshold for pitch changes.

### Safety

- **Dropout:** Open-loop, hold correction, or stop on signal loss.
- **Sat ms / Sat Act:** Correction-saturation timeout and response.
- **Min RPM / Max RPM / Plaus Act:** Plausible RPM range and response.
- **Lock To / Lock Act:** Lock timeout and response.
- **Amp Rec / Amp Rec ms:** Reduced-amplitude recovery action and delay.

### Tools

- **Apply:** Reconfigures feedback immediately.
- **Reset PID:** Clears controller state and feedback counters.
- **Sensor test:** Shows live signal and RPM state.
- **Base preview / Base apply / Base save:** Previews, applies, or saves a base-frequency correction derived from stable running.
- **Setup start / Setup status / Setup apply / Setup stop:** Captures one platter revolution and applies the suggested sensor configuration.
- **Tune start / Tune next / Tune status / Tune apply / Tune stop:** Runs the guided tuning sequence.

## Network

Wi-Fi builds include this menu. See [Web interface](web-interface.md) for setup and access-control details.

### Network overview

- **Status / Web:** Current connection state and browser address.
- **Wi-Fi:** Enables or disables network services.
- **Mode:** Setup AP, Station, or Station plus setup AP.
- **Station / IP/Power / Setup AP / Web access:** Opens the corresponding settings page.
- **Apply:** Saves the edited network settings and reconnects. If another interface has changed the network configuration, select **Refresh** before editing again.
- **Force AP:** Starts setup access point mode.
- **Refresh:** Rebuilds the page with current status.

### Station

- **SSID:** Station network name.
- **Hidden SSID:** Connects to a network which does not advertise its name.
- **Pass:** Station password.

### IP/Power

- **Host:** mDNS and DHCP hostname.
- **DHCP:** Enables DHCP addressing.
- **AP fallback:** Starts the setup AP if station connection fails.
- **Standby:** Network keeps Wi-Fi running in standby; Eco turns Wi-Fi off until a physical wake.

### Setup AP

- **AP SSID / AP pass / AP channel:** Setup access point name, password, and channel.

### Web access

- **Read only:** Allows status viewing but requires PIN unlock for changes.
- **Web PIN:** Shared 4-8 character browser and device PIN.
- **Web home:** Initial browser page.
- **Reset PIN:** Restores `NETWORK_DEFAULT_WEB_PIN`.

## Presets

Selecting a preset slot opens these actions:

- **Load:** Loads the slot into RAM and applies it.
- **Save:** Stores the current motor settings in the slot.
- **Apply name:** Renames the slot from the edit buffer.
- **Clear:** Deletes the stored slot and restores its default name.

See [Settings and presets](settings-and-presets.md) for persistence and preset scope.

## Related documentation

- [Features](features.md)
- [Output configuration](output-configuration.md)
- [Serial interface](serial-interface.md)
- [Web interface](web-interface.md)
- [Closed-loop control](closed-loop-control.md)

## Licence

Commercial use or reproduction is prohibited without written permission and contractual agreement. External libraries remain governed by their own licences. Publication of this repository does not grant rights beyond those notices; contact the author before reuse.

TT Control is open-source software, licensed under the GNU General Public License, version 3 (`GPL-3.0-only`). See [LICENSE](LICENSE) for the full terms.

## Support

If you found TT Control useful and you’d like to support my work, you can [make a donation](https://www.paypal.com/donate/?hosted_button_id=WMLX4PLED9PRE). There’s no pressure or hard sell. TT Control is and always will be open source and you are free to use it as you wish, with the exception of commercial use without prior written permission. I welcome code contributions.

[Back to the project README](../readme.md)
