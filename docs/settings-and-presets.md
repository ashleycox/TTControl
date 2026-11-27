# Settings and presets

TT Control stores settings and presets in LittleFS. The live configuration remains in RAM while the motor runs; flash is written only by explicit save actions and the existing deferred-save paths.

## Main settings

The main settings file contains global controls, three per-speed records, optional closed-loop tuning, display preferences, relay settings for the linear backend, runtime metadata, and preset names. Network credentials and network options are kept in a separate file and schema.

Binary settings files contain:

- A settings-specific magic value.
- File-format version.
- Settings schema version.
- Payload size.
- CRC32 of the payload.

The current `SETTINGS_SCHEMA_VERSION` is defined in `config.h`. Known older layouts are migrated only when their version, size, and CRC match exactly. An unsupported or invalid payload is rejected rather than interpreted as the current structure.

## Save and boot confirmation

A protected settings save keeps the previous bootable configuration in `/settings_good.bin` and marks the new settings as pending. Further saves before reboot retain the same known-good copy. On the next boot, the new file is confirmed only after Core 1 is servicing waveform buffers. If the pending boot fails before confirmation, the following boot restores the known-good file and records `ERR_SETTINGS_ROLLBACK`. Automatic speed and runtime saves update only those two values in the stored configuration.

This protects against a validly written but unusable configuration. It does not replace the hardware interlocks described in [Output configuration](output-configuration.md).

## Presets

TT Control has exactly five preset slots. A compile-time assertion fixes `MAX_PRESET_SLOTS` at five because the stored directory, local interface, serial protocol, and web interface use that layout. You can load, save, rename, clear, import, or export a preset. Clearing a slot deletes it and restores its default name; it does not create a default preset payload.

Preset names are limited to 16 characters. Presets contain motor-tuning data, including:

- Per-speed frequency, phase, gain, filters, amplitude, and startup values.
- Global motor topology, phase count, ramping, braking, and output-tuning values.
- Per-speed closed-loop tuning and the global pitch target mode. These fields remain in the storage and JSON schema even when the closed-loop controller is compiled out.

Loading a preset does not replace:

- Display and input preferences.
- Relay and standby hardware settings.
- Runtime counters.
- Preset names.
- Current speed selection.
- Network settings or credentials.

JSON import accepts the current preset layout. Older shared closed-loop tuning keys are applied to all three speed records when no per-speed tuning array is supplied. Omitted values retain their previous settings. Import validates the data before replacing a slot.

The relevant local-display actions are listed in [User interface](user-interface.md), and command-line import and export are listed in [Serial interface](serial-interface.md).

## Full backup

Wi-Fi builds can export and import a full JSON backup from the Diagnostics page. Export includes motor settings, presets, non-secret network metadata, and a copy of the error log. Import restores the settings, presets, and non-secret network metadata; it does not restore the exported error log. Station passwords, setup access point passwords, and the shared web PIN are not exported.

Preset import and full-backup import are different operations. A preset is portable motor tuning; a full backup is device recovery data.

## Factory reset

Factory reset requires confirmation and will not run while the motor is moving. The firmware forces output off before formatting LittleFS, then restores defaults. A failed mount leaves the existing partition untouched and starts the firmware with RAM defaults. On a new, unformatted partition, run a confirmed factory reset to initialise persistent storage.

## Safe Mode

Hold the primary encoder button during power-on to enter Safe Mode. The firmware bypasses flash settings and starts with conservative factory defaults in RAM, zero initial waveform amplitude, no filters, and nominal phase values.

Safe Mode is read-only for the whole boot session:

- Settings and presets are not written or reloaded.
- Runtime counters and boot confirmation are not written.
- Network configuration and error logs are not written.
- Wi-Fi remains off.

Serial diagnostics remain available when `SERIAL_MONITOR_ENABLE` is `1`. Leave Safe Mode by rebooting, or use the local-display exit action when a display is compiled; the next boot attempts a normal flash load unless the encoder is held again.

## Flash wear

LittleFS provides wear levelling, but the firmware still avoids repeated writes. Live tuning changes remain in RAM until saved. Do not call `save` continuously from the serial or web interface while adjusting a value.

## Related documentation

- [Features](features.md)
- [Output configuration](output-configuration.md)
- [Serial interface](serial-interface.md)
- [Web interface](web-interface.md)

## Licence

Commercial use or reproduction is prohibited without written permission and contractual agreement. External libraries remain governed by their own licences. Publication of this repository does not grant rights beyond those notices; contact the author before reuse.

TT Control is open-source software, licensed under the GNU General Public License, version 3 (`GPL-3.0-only`). See [LICENSE](LICENSE) for the full terms.

## Support

If you found TT Control useful and you’d like to support my work, you can [make a donation](https://www.paypal.com/donate/?hosted_button_id=WMLX4PLED9PRE). There’s no pressure or hard sell. TT Control is and always will be open source and you are free to use it as you wish, with the exception of commercial use without prior written permission. I welcome code contributions.

[Back to the project README](../readme.md)
