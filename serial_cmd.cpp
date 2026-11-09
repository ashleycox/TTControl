/*
 * TT Control, advanced sinusoidal control of multi-phase turntable motors
 * Created by Ashley Cox at The Blind Man’s Workshop
 * https://theblindmansworkshop.com
 * No part of this code may be used or reproduced for commercial purposes without written permission and contractual agreement
 * All external libraries and frameworks are the property of their respective authors and governed by their respective licenses
 */

#include "serial_cmd.h"
#include "ui.h"
#include "error_handler.h"
#include "hal.h"
#include "amp_monitor.h"
#include "network_manager.h"
#include "system_monitor.h"
#include "speed_feedback.h"
#include "waveform.h"
#include "power_stage.h"
#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdlib.h>

extern UserInterface ui;

/*
 * --- CLI Registry ---
 * Registry-backed settings share one list command, one get command, and one set
 * command. Each setter is responsible for clamping and applying live side
 * effects such as waveform reconfiguration.
 */
struct SettingItem {
    String name;
    std::function<String()> get;
    std::function<void(String)> set;
};

std::vector<SettingItem> registry;
bool cliInitialized = false;
static const size_t SERIAL_COMMAND_BUFFER_SIZE = 4096;
static const size_t SERIAL_BYTES_PER_POLL = 128;
static const size_t SERIAL_MAX_COMMAND_ARGS = 6;

enum SerialSettingType : uint8_t {
    SERIAL_SETTING_BOOL,
    SERIAL_SETTING_INT,
    SERIAL_SETTING_FLOAT
};

struct SerialSettingRule {
    const char* name;
    SerialSettingType type;
    float minValue;
    float maxValue;
};

static const SerialSettingRule SERIAL_SETTING_RULES[] = {
    {"brightness", SERIAL_SETTING_INT, 0, 255},
    {"ramp", SERIAL_SETTING_INT, 0, 1},
    {"pitch_step", SERIAL_SETTING_FLOAT, 0.01f, 1.0f},
    {"rev_enc", SERIAL_SETTING_BOOL, 0, 1},
    {"saver_mode", SERIAL_SETTING_INT, 0, 2},
    {"show_cpu", SERIAL_SETTING_BOOL, 0, 1},
    {"show_memory", SERIAL_SETTING_BOOL, 0, 1},
    {"show_flash", SERIAL_SETTING_BOOL, 0, 1},
    {"phase_mode", SERIAL_SETTING_INT, 1, MAX_PHASE_MODE},
    {"motor_topology", SERIAL_SETTING_INT, MOTOR_TOPOLOGY_CUSTOM, MOTOR_TOPOLOGY_THREE_PHASE},
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_3PWM_BRIDGE
    {"active_braking", SERIAL_SETTING_BOOL, 0, 1},
#endif
    {"phase_slew", SERIAL_SETTING_FLOAT, 0, 3600},
    {"gain_slew", SERIAL_SETTING_FLOAT, 0, 1000},
    {"max_amp", SERIAL_SETTING_INT, 0, 100},
    {"vf_blend", SERIAL_SETTING_INT, 0, 100},
    {"vf_low_freq", SERIAL_SETTING_FLOAT, 0.0f, 50.0f},
    {"vf_low_level", SERIAL_SETTING_INT, 0, 100},
    {"vf_mid_freq", SERIAL_SETTING_FLOAT, 0.0f, 100.0f},
    {"vf_mid_level", SERIAL_SETTING_INT, 0, 100},
    {"vf_base_freq", SERIAL_SETTING_FLOAT, MIN_OUTPUT_FREQUENCY_HZ, MAX_OUTPUT_FREQUENCY_HZ},
#if CLOSED_LOOP_SPEED_ENABLE
    {"cl_enable", SERIAL_SETTING_BOOL, 0, 1},
    {"cl_control", SERIAL_SETTING_INT, CLOSED_LOOP_CONTROL_MONITOR, CLOSED_LOOP_CONTROL_CORRECT},
    {"cl_mode", SERIAL_SETTING_INT, CLOSED_LOOP_SENSOR_PULSE, CLOSED_LOOP_SENSOR_QUADRATURE},
    {"cl_target_rpm", SERIAL_SETTING_FLOAT, 1.0f, 120.0f},
    {"cl_counts", SERIAL_SETTING_INT, 1, 20000},
    {"cl_edge", SERIAL_SETTING_INT, CLOSED_LOOP_EDGE_RISING, CLOSED_LOOP_EDGE_CHANGE},
    {"cl_quad", SERIAL_SETTING_INT, CLOSED_LOOP_QUAD_X1, CLOSED_LOOP_QUAD_X4},
    {"cl_reverse", SERIAL_SETTING_BOOL, 0, 1},
    {"cl_dir_fault", SERIAL_SETTING_INT, CLOSED_LOOP_FAULT_IGNORE, CLOSED_LOOP_FAULT_STOP},
    {"cl_debounce_us", SERIAL_SETTING_INT, 0, 50000},
    {"cl_timeout_ms", SERIAL_SETTING_INT, 100, 10000},
    {"cl_engage_ms", SERIAL_SETTING_INT, 0, 30000},
    {"cl_update_ms", SERIAL_SETTING_INT, 20, 1000},
    {"cl_filter", SERIAL_SETTING_FLOAT, 0.01f, 1.0f},
    {"cl_deadband", SERIAL_SETTING_FLOAT, 0.0f, 5.0f},
    {"cl_lock_tol", SERIAL_SETTING_FLOAT, 0.01f, 5.0f},
    {"cl_lock_ms", SERIAL_SETTING_INT, 0, 30000},
    {"cl_kp", SERIAL_SETTING_FLOAT, 0.0f, 20.0f},
    {"cl_ki", SERIAL_SETTING_FLOAT, 0.0f, 20.0f},
    {"cl_kd", SERIAL_SETTING_FLOAT, 0.0f, 20.0f},
    {"cl_i_limit", SERIAL_SETTING_FLOAT, 0.0f, 50.0f},
    {"cl_corr_limit", SERIAL_SETTING_FLOAT, 0.0f, 100.0f},
    {"cl_slew", SERIAL_SETTING_FLOAT, 0.0f, 100.0f},
    {"cl_dropout", SERIAL_SETTING_INT, CLOSED_LOOP_DROPOUT_OPEN_LOOP, CLOSED_LOOP_DROPOUT_STOP},
    {"cl_req_signal", SERIAL_SETTING_BOOL, 0, 1},
    {"cl_req_near", SERIAL_SETTING_BOOL, 0, 1},
    {"cl_engage_tol", SERIAL_SETTING_FLOAT, 0.01f, 20.0f},
    {"cl_ramp_mode", SERIAL_SETTING_INT, CLOSED_LOOP_RAMP_DISABLED, CLOSED_LOOP_RAMP_TRACK},
    {"cl_ramp_kp", SERIAL_SETTING_FLOAT, 0.0f, 5.0f},
    {"cl_ramp_limit", SERIAL_SETTING_FLOAT, 0.0f, 20.0f},
    {"cl_pitch_slew", SERIAL_SETTING_FLOAT, 0.0f, 200.0f},
    {"cl_pitch_mode", SERIAL_SETTING_INT, CLOSED_LOOP_PITCH_TARGET_FIXED, CLOSED_LOOP_PITCH_TARGET_FOLLOW},
    {"cl_pitch_reset", SERIAL_SETTING_FLOAT, 0.0f, 20.0f},
    {"cl_sat_ms", SERIAL_SETTING_INT, 0, 60000},
    {"cl_sat_action", SERIAL_SETTING_INT, CLOSED_LOOP_FAULT_IGNORE, CLOSED_LOOP_FAULT_STOP},
    {"cl_min_rpm", SERIAL_SETTING_FLOAT, 0.0f, 120.0f},
    {"cl_max_rpm", SERIAL_SETTING_FLOAT, 1.0f, 200.0f},
    {"cl_plaus_action", SERIAL_SETTING_INT, CLOSED_LOOP_FAULT_IGNORE, CLOSED_LOOP_FAULT_STOP},
    {"cl_lock_timeout", SERIAL_SETTING_INT, 0, 60000},
    {"cl_lock_action", SERIAL_SETTING_INT, CLOSED_LOOP_FAULT_IGNORE, CLOSED_LOOP_FAULT_STOP},
    {"cl_amp_recovery", SERIAL_SETTING_INT, CLOSED_LOOP_AMP_RECOVERY_OFF, CLOSED_LOOP_AMP_RECOVERY_RESTORE},
    {"cl_amp_recovery_ms", SERIAL_SETTING_INT, 0, 30000},
#endif
#if AMP_MONITOR_ENABLE
    {"amp_warn", SERIAL_SETTING_FLOAT, AMP_TEMP_MIN_C, AMP_TEMP_MAX_C},
    {"amp_shutdown", SERIAL_SETTING_FLOAT, AMP_TEMP_MIN_C, AMP_TEMP_MAX_C},
#endif
    {"smooth_switch", SERIAL_SETTING_BOOL, 0, 1},
    {"switch_ramp", SERIAL_SETTING_INT, 1, 5},
    {"brake_mode", SERIAL_SETTING_INT, 0, 3},
    {"brake_duration", SERIAL_SETTING_FLOAT, 0.0f, 10.0f},
    {"brake_pulse_gap", SERIAL_SETTING_FLOAT, 0.1f, 2.0f},
    {"brake_start_freq", SERIAL_SETTING_FLOAT, 10.0f, 200.0f},
    {"brake_stop_freq", SERIAL_SETTING_FLOAT, 0.0f, 50.0f},
    {"brake_cutoff", SERIAL_SETTING_FLOAT, 0.0f, 50.0f},
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM && (ENABLE_STANDBY || ENABLE_MUTE_RELAYS)
    {"relay_active_high", SERIAL_SETTING_BOOL, 0, 1},
#endif
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM && ENABLE_MUTE_RELAYS
    {"relay_delay", SERIAL_SETTING_INT, 0, 10},
#endif
    {"freq", SERIAL_SETTING_FLOAT, MIN_OUTPUT_FREQUENCY_HZ, MAX_OUTPUT_FREQUENCY_HZ},
    {"phase1", SERIAL_SETTING_FLOAT, -360.0f, 360.0f},
    {"phase2", SERIAL_SETTING_FLOAT, -360.0f, 360.0f},
    {"phase3", SERIAL_SETTING_FLOAT, -360.0f, 360.0f},
    {"gain1", SERIAL_SETTING_INT, 50, 150},
    {"gain2", SERIAL_SETTING_INT, 50, 150},
    {"gain3", SERIAL_SETTING_INT, 50, 150},
#if ENABLE_4_CHANNEL_SUPPORT
    {"phase4", SERIAL_SETTING_FLOAT, -360.0f, 360.0f},
    {"gain4", SERIAL_SETTING_INT, 50, 150},
#endif
    {"soft_start", SERIAL_SETTING_FLOAT, 0.0f, 10.0f},
    {"kick", SERIAL_SETTING_INT, 1, 4},
    {"kick_dur", SERIAL_SETTING_INT, 0, 15},
    {"filter", SERIAL_SETTING_INT, 0, 2},
    {"reduced_amp", SERIAL_SETTING_INT, 10, 100},
    {"amp_delay", SERIAL_SETTING_INT, 0, 60},
    {"pitch", SERIAL_SETTING_FLOAT, -100.0f, 100.0f}
};

static const char* speedName(SpeedMode speed) {
    if (speed == SPEED_33) return "33 RPM";
    if (speed == SPEED_45) return "45 RPM";
    return "78 RPM";
}

static const char* motorStateName() {
    if (motor.isRelayTestMode()) return "RELAY TEST";
    switch (motor.getState()) {
        case STATE_STANDBY: return "STANDBY";
        case STATE_STOPPED: return "STOPPED";
        case STATE_STARTING: return "STARTING";
        case STATE_RUNNING: return motor.isSpeedRamping() ? "RAMPING" : "RUNNING";
        case STATE_STOPPING: return "BRAKING";
    }
    return "UNKNOWN";
}

static const char* brakeModeName(uint8_t mode) {
    switch (mode) {
        case BRAKE_OFF: return "Off";
        case BRAKE_PULSE: return "Pulse";
        case BRAKE_RAMP: return "Ramp";
        case BRAKE_SOFT_STOP: return "Soft Stop";
    }
    return "Invalid";
}

static const char* filterName(uint8_t filter) {
    switch (filter) {
        case FILTER_NONE: return "None";
        case FILTER_IIR: return "IIR";
        case FILTER_FIR: return "FIR";
    }
    return "Invalid";
}

static const char* rampTypeName(uint8_t ramp) {
    return ramp == RAMP_SCURVE ? "S-Curve" : "Linear";
}

#if CLOSED_LOOP_SPEED_ENABLE
static const char* closedLoopSensorName(uint8_t mode) {
    return mode == CLOSED_LOOP_SENSOR_QUADRATURE ? "Quadrature" : "Pulse";
}

static const char* closedLoopControlName(uint8_t mode) {
    return mode == CLOSED_LOOP_CONTROL_CORRECT ? "Correct" : "Monitor";
}

static const char* closedLoopRampName(uint8_t mode) {
    return mode == CLOSED_LOOP_RAMP_TRACK ? "Track" : "Off";
}

static const char* closedLoopFaultActionName(uint8_t action) {
    if (action == CLOSED_LOOP_FAULT_STOP) return "Stop";
    if (action == CLOSED_LOOP_FAULT_WARN) return "Warn";
    return "Ignore";
}

static const char* closedLoopDropoutName(uint8_t action) {
    if (action == CLOSED_LOOP_DROPOUT_STOP) return "Stop";
    if (action == CLOSED_LOOP_DROPOUT_HOLD) return "Hold";
    return "Open loop";
}

static const char* closedLoopAmpRecoveryName(uint8_t mode) {
    if (mode == CLOSED_LOOP_AMP_RECOVERY_RESTORE) return "Restore";
    if (mode == CLOSED_LOOP_AMP_RECOVERY_WARN) return "Warn";
    return "Off";
}

static const char* closedLoopPitchTargetName(uint8_t mode) {
    return mode == CLOSED_LOOP_PITCH_TARGET_FIXED ? "Fixed" : "Follow pitch";
}

static const char* closedLoopDirectionName(int8_t direction) {
    if (direction == SPEED_FEEDBACK_DIR_FORWARD) return "Forward";
    if (direction == SPEED_FEEDBACK_DIR_REVERSE) return "Reverse";
    return "Unknown";
}
#endif

static void printPresetList();
static void printSettingsDump();
static void handlePresetCommand(const String& input);
static void handleRelayTestCommand(const String& input);
static void handleWifiCommand(const String& input);
static void updateWifiSerialTasks();
static void printSafetyDiagnostic();
#if CLOSED_LOOP_SPEED_ENABLE
static void printClosedLoopStatus();
static void handleClosedLoopCommand(const String& input);
static void printClosedLoopSetupStatus();
static void printClosedLoopHealth();
static void printClosedLoopTrend();
#endif

static int clampInt(int value, int minValue, int maxValue) {
    if (value < minValue) return minValue;
    if (value > maxValue) return maxValue;
    return value;
}

static float clampFloat(float value, float minValue, float maxValue) {
    if (!isfinite(value)) return minValue;
    if (value < minValue) return minValue;
    if (value > maxValue) return maxValue;
    return value;
}

static const char* onOffText(bool value) {
    return value ? "ON" : "OFF";
}

static const char* yesNoText(bool value) {
    return value ? "YES" : "NO";
}

static void printDiagCheck(const char* label, bool pass, bool& ok) {
    Serial.print(pass ? "PASS: " : "FAIL: ");
    Serial.println(label);
    if (!pass) ok = false;
}

static const char* networkModeName(uint8_t mode) {
    if (mode == NETWORK_MODE_STA) return "Station";
    if (mode == NETWORK_MODE_STA_AP) return "Station + setup AP";
    return "Setup AP";
}

static const char* networkStandbyModeName(uint8_t mode) {
    return mode == NETWORK_STANDBY_ECO ? "Eco standby" : "Network standby";
}

static String ipBytesToString(const uint8_t bytes[4]) {
    String out;
    out.reserve(15);
    out += String(bytes[0]);
    out += ".";
    out += String(bytes[1]);
    out += ".";
    out += String(bytes[2]);
    out += ".";
    out += String(bytes[3]);
    return out;
}

static bool parseBoolValue(String value, bool& out) {
    // Accept common serial-friendly forms instead of forcing users to remember numeric booleans.
    value.trim();
    value.toLowerCase();
    if (value == "1" || value == "on" || value == "yes" || value == "true" || value == "y") {
        out = true;
        return true;
    }
    if (value == "0" || value == "off" || value == "no" || value == "false" || value == "n") {
        out = false;
        return true;
    }
    return false;
}

static const SerialSettingRule* findSerialSettingRule(const String& key) {
    for (const SerialSettingRule& rule : SERIAL_SETTING_RULES) {
        if (key == rule.name) return &rule;
    }
    return nullptr;
}

static bool parseStrictInt(String value, int& out) {
    value.trim();
    if (value.length() == 0) return false;

    const char* start = value.c_str();
    char* end = nullptr;
    errno = 0;
    long parsed = strtol(start, &end, 10);
    if (errno != 0 || end == start || *end != 0) return false;
    if (parsed < INT_MIN || parsed > INT_MAX) return false;

    out = (int)parsed;
    return true;
}

static bool parsePresetSlot(const String& value, uint8_t& slot) {
    int slotNumber;
    if (!parseStrictInt(value, slotNumber) || slotNumber < 1 || slotNumber > MAX_PRESET_SLOTS) {
        Serial.println("Invalid preset slot (1-5).");
        return false;
    }
    slot = slotNumber - 1;
    return true;
}

static bool parseStrictFloat(String value, float& out) {
    value.trim();
    if (value.length() == 0) return false;

    const char* start = value.c_str();
    char* end = nullptr;
    errno = 0;
    float parsed = strtof(start, &end);
    if (errno != 0 || end == start || *end != 0 || !isfinite(parsed)) return false;

    out = parsed;
    return true;
}

static const char* serialSettingTypeText(SerialSettingType type) {
    if (type == SERIAL_SETTING_BOOL) return "boolean";
    if (type == SERIAL_SETTING_INT) return "integer";
    return "number";
}

static bool normalizeSerialSettingValue(const String& key, const String& rawValue, String& normalized, const char*& expectedType) {
    const SerialSettingRule* rule = findSerialSettingRule(key);
    if (!rule) {
        normalized = rawValue;
        expectedType = "value";
        return true;
    }

    expectedType = serialSettingTypeText(rule->type);

    if (rule->type == SERIAL_SETTING_BOOL) {
        bool parsed = false;
        if (!parseBoolValue(rawValue, parsed)) return false;
        normalized = parsed ? "1" : "0";
        return true;
    }

    if (rule->type == SERIAL_SETTING_INT) {
        int parsed = 0;
        if (!parseStrictInt(rawValue, parsed)) return false;
        parsed = clampInt(parsed, (int)rule->minValue, (int)rule->maxValue);
        normalized = String(parsed);
        return true;
    }

    float parsed = 0.0f;
    if (!parseStrictFloat(rawValue, parsed)) return false;
    parsed = clampFloat(parsed, rule->minValue, rule->maxValue);
    normalized = String(parsed, 6);
    return true;
}

static bool isSerialCommandAllowedWhileLocked(const String& input) {
    // Locked devices still allow read-only diagnostics plus unlock/lock commands.
    return input == "help" ||
           input == "status" ||
           input == "i" ||
           input == "list" ||
           input.startsWith("get ") ||
           input == "dump settings" ||
           input == "error dump" ||
           input == "diag safety" ||
           input == "lock" ||
           input.startsWith("unlock ");
}

static void handleUiLockCommand(const String& input) {
    // The device lock is backed by NetworkManager because web and serial share the same PIN/access policy.
    if (input == "lock") {
        networkManager.lockDevice();
        Serial.println(networkManager.isDeviceLocked() ? "UI locked." : "UI lock is not enabled.");
        return;
    }

    if (input.startsWith("unlock ")) {
        String pin = input.substring(7);
        pin.trim();
        if (networkManager.unlockDevice(pin.c_str())) {
            Serial.println("UI unlocked.");
        } else {
            Serial.println("Incorrect PIN.");
        }
        return;
    }

    if (safeModeActive) {
        Serial.println("Safe Mode is read-only.");
        return;
    }

    NetworkConfig previous = networkManager.getConfig();
    if (input.startsWith("ui lock ")) {
        bool enabled = false;
        if (!parseBoolValue(input.substring(8), enabled)) {
            Serial.println("Usage: ui lock <on|off>");
            return;
        }
        networkManager.setDeviceLockEnabled(enabled);
        if (!networkManager.save()) {
            networkManager.getConfig() = previous;
            networkManager.unlockDevice(previous.webPin);
            Serial.println("Could not save the UI lock setting.");
            return;
        }
        Serial.print("UI lock ");
        Serial.println(enabled ? "enabled." : "disabled.");
        return;
    }

    if (input.startsWith("ui pin ")) {
        String pin = input.substring(7);
        pin.trim();
        if (!networkManager.setWebPin(pin.c_str())) {
            Serial.println("PIN must be 4 to 8 characters.");
            return;
        }
        if (!networkManager.save()) {
            networkManager.getConfig() = previous;
            networkManager.unlockDevice(previous.webPin);
            Serial.println("Could not save the PIN.");
            return;
        }
        Serial.println("PIN saved.");
    }
}

static bool parseNetworkMode(String value, uint8_t& mode) {
    // Parse both numeric menu-style input and descriptive names for scripts.
    value.trim();
    value.toLowerCase();
    value.replace("-", "_");
    if (value == "0" || value == "ap" || value == "setup" || value == "setup_ap") {
        mode = NETWORK_MODE_AP;
        return true;
    }
    if (value == "1" || value == "sta" || value == "station" || value == "client") {
        mode = NETWORK_MODE_STA;
        return true;
    }
    if (value == "2" || value == "sta_ap" || value == "station_ap" || value == "station_setup" ||
        value == "both") {
        mode = NETWORK_MODE_STA_AP;
        return true;
    }
    return false;
}

static bool parseNetworkStandbyMode(String value, uint8_t& mode) {
    value.trim();
    value.toLowerCase();
    value.replace("-", "_");
    if (value == "0" || value == "network" || value == "network_standby") {
        mode = NETWORK_STANDBY_NETWORK;
        return true;
    }
    if (value == "1" || value == "eco" || value == "eco_standby") {
        mode = NETWORK_STANDBY_ECO;
        return true;
    }
    return false;
}

static bool parseIpv4(const String& value, uint8_t out[4]) {
    // Strict dotted decimal parser. String::toInt() alone would accept partial tokens, so each character is checked before conversion.
    int start = 0;
    for (int part = 0; part < 4; part++) {
        int dot = value.indexOf('.', start);
        if (part < 3 && dot < 0) return false;
        if (part == 3 && dot >= 0) return false;

        String piece = part < 3 ? value.substring(start, dot) : value.substring(start);
        if (piece.length() == 0 || piece.length() > 3) return false;
        for (size_t i = 0; i < piece.length(); i++) {
            char c = piece.charAt(i);
            if (c < '0' || c > '9') return false;
        }

        int parsed = piece.toInt();
        if (parsed < 0 || parsed > 255) return false;
        out[part] = (uint8_t)parsed;
        start = dot + 1;
    }
    return true;
}

static bool copyConfigString(char* target, size_t targetSize, const String& value, const char* label) {
    // NetworkConfig uses fixed-size char arrays. Reject overlong serial input instead of truncating credentials silently.
    if (!target || targetSize == 0) return false;
    if (value.length() >= targetSize) {
        Serial.print(label);
        Serial.print(" is too long. Maximum characters: ");
        Serial.println(targetSize - 1);
        return false;
    }

    strncpy(target, value.c_str(), targetSize - 1);
    target[targetSize - 1] = 0;
    return true;
}

static bool parseCommandArgs(const String& text, std::vector<String>& args) {
    // Splits serial commands into tokens while preserving quoted SSIDs/passwords and allowing simple backslash escapes inside quotes.
    args.clear();

    String current;
    bool tokenActive = false;
    bool inQuote = false;
    char quoteChar = 0;

    for (size_t i = 0; i < text.length(); i++) {
        char c = text.charAt(i);

        if (inQuote) {
            if (c == quoteChar) {
                inQuote = false;
            } else if (c == '\\' && i + 1 < text.length()) {
                i++;
                current += text.charAt(i);
                tokenActive = true;
            } else {
                current += c;
                tokenActive = true;
            }
            continue;
        }

        if (c == '"' || c == '\'') {
            inQuote = true;
            quoteChar = c;
            tokenActive = true;
        } else if (c == ' ' || c == '\t') {
            if (tokenActive) {
                if (args.size() == SERIAL_MAX_COMMAND_ARGS) return false;
                args.push_back(current);
                current = "";
                tokenActive = false;
            }
        } else {
            current += c;
            tokenActive = true;
        }
    }

    if (inQuote) return false;
    if (tokenActive) {
        if (args.size() == SERIAL_MAX_COMMAND_ARGS) return false;
        args.push_back(current);
    }
    return true;
}

enum WifiWizardStep : uint8_t {
    // Ordered wizard states. State transitions are handled explicitly below so station-only, AP-only, and mixed modes can skip irrelevant prompts.
    WIFI_WIZARD_IDLE = 0,
    WIFI_WIZARD_MODE,
    WIFI_WIZARD_SCAN_CHOICE,
    WIFI_WIZARD_SCAN_WAIT,
    WIFI_WIZARD_SSID,
    WIFI_WIZARD_HIDDEN,
    WIFI_WIZARD_PASSWORD,
    WIFI_WIZARD_DHCP,
    WIFI_WIZARD_STATIC_IP,
    WIFI_WIZARD_GATEWAY,
    WIFI_WIZARD_SUBNET,
    WIFI_WIZARD_DNS,
    WIFI_WIZARD_HOSTNAME,
    WIFI_WIZARD_AP_FALLBACK,
    WIFI_WIZARD_AP_SSID,
    WIFI_WIZARD_AP_PASSWORD,
    WIFI_WIZARD_AP_CHANNEL,
    WIFI_WIZARD_CONFIRM
};

static const uint8_t WIFI_WIZARD_MAX_SCAN_RESULTS = 12;
static bool wifiWizardActive = false;
static WifiWizardStep wifiWizardStep = WIFI_WIZARD_IDLE;
static NetworkConfig wifiWizardConfig;
static String wifiWizardScanSsids[WIFI_WIZARD_MAX_SCAN_RESULTS];
static uint8_t wifiWizardScanCount = 0;
#if NETWORK_ENABLE
static bool wifiScanActive = false;
static bool wifiScanForWizard = false;
static uint32_t wifiScanStartedMs = 0;
#endif

static bool wizardNeedsStation() {
    // Station prompts are only needed when the selected mode will connect to an existing Wi-Fi network.
    return wifiWizardConfig.mode == NETWORK_MODE_STA || wifiWizardConfig.mode == NETWORK_MODE_STA_AP;
}

static bool wizardNeedsApConfig() {
    // Setup AP settings are needed for AP mode, mixed mode, or station fallback.
    return wifiWizardConfig.mode == NETWORK_MODE_AP ||
           wifiWizardConfig.mode == NETWORK_MODE_STA_AP ||
           (wifiWizardConfig.mode == NETWORK_MODE_STA && wifiWizardConfig.apFallback);
}

static void printWifiConfigSummary(const NetworkConfig& cfg) {
    Serial.print("Enabled: ");
    Serial.println(onOffText(cfg.enabled));
    Serial.print("Mode: ");
    Serial.println(networkModeName(cfg.mode));
    Serial.print("Standby: ");
    Serial.println(networkStandbyModeName(cfg.standbyMode));
    Serial.print("Hostname: ");
    Serial.println(cfg.hostname);
    Serial.print("Station SSID: ");
    Serial.println(cfg.ssid[0] ? cfg.ssid : "(not set)");
    Serial.print("Hidden SSID: ");
    Serial.println(onOffText(cfg.hiddenSsid));
    Serial.print("Station password: ");
    Serial.println(cfg.password[0] ? "(saved)" : "(open/none)");
    Serial.print("DHCP: ");
    Serial.println(onOffText(cfg.dhcp));
    if (!cfg.dhcp) {
        Serial.print("Static IP: ");
        Serial.println(ipBytesToString(cfg.staticIp));
        Serial.print("Gateway: ");
        Serial.println(ipBytesToString(cfg.gateway));
        Serial.print("Subnet: ");
        Serial.println(ipBytesToString(cfg.subnet));
        Serial.print("DNS: ");
        Serial.println(ipBytesToString(cfg.dns));
    }
    Serial.print("AP fallback: ");
    Serial.println(onOffText(cfg.apFallback));
    Serial.print("Setup AP SSID: ");
    Serial.println(cfg.apSsid[0] ? cfg.apSsid : "(not set)");
    Serial.print("Setup AP password: ");
    Serial.println(cfg.apPassword[0] ? "(saved)" : "(open)");
    Serial.print("Setup AP channel: ");
    Serial.println(cfg.apChannel);
    Serial.print("Read-only mode: ");
    Serial.println(onOffText(cfg.readOnlyMode));
    Serial.print("Device UI lock: ");
    Serial.println(onOffText(cfg.deviceLockEnabled));
    Serial.print("Shared PIN: ");
    Serial.println(cfg.webPin[0] ? "(set)" : "(not set)");
}

static void promptWifiWizardStep();

static void setWifiWizardStep(WifiWizardStep step) {
    // Every state transition immediately prints the next prompt so the serial UI stays usable without a separate redraw loop.
    wifiWizardStep = step;
    promptWifiWizardStep();
}

static void setWizardStepAfterStationConfig() {
    if (wizardNeedsStation()) {
        setWifiWizardStep(WIFI_WIZARD_SCAN_CHOICE);
    } else {
        setWifiWizardStep(WIFI_WIZARD_HOSTNAME);
    }
}

static void setWizardStepAfterDhcpChoice() {
    if (wifiWizardConfig.dhcp) {
        setWifiWizardStep(WIFI_WIZARD_HOSTNAME);
    } else {
        setWifiWizardStep(WIFI_WIZARD_STATIC_IP);
    }
}

static void setWizardStepAfterHostname() {
    if (wifiWizardConfig.mode == NETWORK_MODE_STA) {
        setWifiWizardStep(WIFI_WIZARD_AP_FALLBACK);
    } else if (wizardNeedsApConfig()) {
        setWifiWizardStep(WIFI_WIZARD_AP_SSID);
    } else {
        setWifiWizardStep(WIFI_WIZARD_CONFIRM);
    }
}

static void setWizardStepAfterFallback() {
    if (wizardNeedsApConfig()) {
        setWifiWizardStep(WIFI_WIZARD_AP_SSID);
    } else {
        setWifiWizardStep(WIFI_WIZARD_CONFIRM);
    }
}

static void promptWifiWizardStep() {
    if (!wifiWizardActive) return;

    switch (wifiWizardStep) {
        case WIFI_WIZARD_MODE:
            Serial.println();
            Serial.println("Wi-Fi setup wizard. Type 'cancel' at any prompt to exit.");
            Serial.println("Choose network mode:");
            Serial.println("  1 = Station + setup AP");
            Serial.println("  2 = Station only");
            Serial.println("  3 = Setup AP only");
            Serial.print("Mode [");
            Serial.print(networkModeName(wifiWizardConfig.mode));
            Serial.println("]:");
            break;
        case WIFI_WIZARD_SCAN_CHOICE:
            Serial.print("Scan for nearby Wi-Fi networks? [");
            Serial.print(wifiWizardScanCount ? "n" : "y");
            Serial.println("]:");
            break;
        case WIFI_WIZARD_SCAN_WAIT:
            Serial.println("Scanning. Results will print when ready.");
            break;
        case WIFI_WIZARD_SSID:
            if (wifiWizardScanCount > 0) {
                Serial.println("Enter a network number from the scan list, or type the SSID manually.");
            }
            Serial.print("Station SSID [");
            Serial.print(wifiWizardConfig.ssid[0] ? wifiWizardConfig.ssid : "required");
            Serial.println("]:");
            break;
        case WIFI_WIZARD_PASSWORD:
            Serial.println("Station password. Leave blank for an open network, or enter '-' to keep the saved password.");
            Serial.print("Password [");
            Serial.print(wifiWizardConfig.password[0] ? "saved" : "open");
            Serial.println("]:");
            break;
        case WIFI_WIZARD_HIDDEN:
            Serial.print("Is this a hidden SSID? [");
            Serial.print(wifiWizardConfig.hiddenSsid ? "y" : "n");
            Serial.println("]:");
            break;
        case WIFI_WIZARD_DHCP:
            Serial.print("Use DHCP? [");
            Serial.print(wifiWizardConfig.dhcp ? "y" : "n");
            Serial.println("]:");
            break;
        case WIFI_WIZARD_STATIC_IP:
            Serial.print("Static IP [");
            Serial.print(ipBytesToString(wifiWizardConfig.staticIp));
            Serial.println("]:");
            break;
        case WIFI_WIZARD_GATEWAY:
            Serial.print("Gateway [");
            Serial.print(ipBytesToString(wifiWizardConfig.gateway));
            Serial.println("]:");
            break;
        case WIFI_WIZARD_SUBNET:
            Serial.print("Subnet [");
            Serial.print(ipBytesToString(wifiWizardConfig.subnet));
            Serial.println("]:");
            break;
        case WIFI_WIZARD_DNS:
            Serial.print("DNS [");
            Serial.print(ipBytesToString(wifiWizardConfig.dns));
            Serial.println("]:");
            break;
        case WIFI_WIZARD_HOSTNAME:
            Serial.print("Hostname [");
            Serial.print(wifiWizardConfig.hostname[0] ? wifiWizardConfig.hostname : NETWORK_DEFAULT_HOSTNAME);
            Serial.println("]:");
            break;
        case WIFI_WIZARD_AP_FALLBACK:
            Serial.print("Start setup AP if station connection fails? [");
            Serial.print(wifiWizardConfig.apFallback ? "y" : "n");
            Serial.println("]:");
            break;
        case WIFI_WIZARD_AP_SSID:
            Serial.print("Setup AP SSID [");
            Serial.print(wifiWizardConfig.apSsid[0] ? wifiWizardConfig.apSsid : NETWORK_DEFAULT_AP_SSID);
            Serial.println("]:");
            break;
        case WIFI_WIZARD_AP_PASSWORD:
            Serial.println("Setup AP password. Leave blank for an open setup AP, or enter '-' to keep the saved password.");
            Serial.print("Setup AP password [");
            Serial.print(wifiWizardConfig.apPassword[0] ? "saved" : "open");
            Serial.println("]:");
            break;
        case WIFI_WIZARD_AP_CHANNEL:
            Serial.print("Setup AP channel 1-13 [");
            Serial.print(wifiWizardConfig.apChannel);
            Serial.println("]:");
            break;
        case WIFI_WIZARD_CONFIRM:
            Serial.println();
            Serial.println("--- Wi-Fi wizard summary ---");
            printWifiConfigSummary(wifiWizardConfig);
            Serial.println("----------------------------");
            Serial.println("Save these settings and reconnect now? [y/n]:");
            break;
        default:
            break;
    }
}

static void startWifiWizard() {
    // Work on a temporary config copy until the user confirms, so cancelling the wizard cannot partially change the live network.
    if (!networkManager.isAvailable()) {
        Serial.println("Network support is not enabled in this build.");
        return;
    }

    wifiWizardConfig = networkManager.getConfig();
    wifiWizardConfig.enabled = true;
    if (wifiWizardConfig.mode == NETWORK_MODE_AP && wifiWizardConfig.ssid[0] == 0) {
        wifiWizardConfig.mode = NETWORK_MODE_STA_AP;
    }
    if (wifiWizardConfig.mode > NETWORK_MODE_STA_AP) wifiWizardConfig.mode = NETWORK_MODE_STA_AP;
    if (wifiWizardConfig.apChannel < 1 || wifiWizardConfig.apChannel > 13) {
        wifiWizardConfig.apChannel = NETWORK_DEFAULT_AP_CHANNEL;
    }
    if (wifiWizardConfig.hostname[0] == 0) {
        copyConfigString(wifiWizardConfig.hostname, sizeof(wifiWizardConfig.hostname), NETWORK_DEFAULT_HOSTNAME, "Hostname");
    }
    if (wifiWizardConfig.apSsid[0] == 0) {
        copyConfigString(wifiWizardConfig.apSsid, sizeof(wifiWizardConfig.apSsid), NETWORK_DEFAULT_AP_SSID, "Setup AP SSID");
    }

    wifiWizardScanCount = 0;
    wifiWizardActive = true;
    setWifiWizardStep(WIFI_WIZARD_MODE);
}

static bool startWifiScan(bool forWizard) {
#if NETWORK_ENABLE
    // Wi-Fi scans are asynchronous. updateWifiSerialTasks() prints results later so motor/UI polling is not blocked by a scan.
    if (!networkManager.isAvailable()) {
        Serial.println("Network support is not enabled in this build.");
        return false;
    }
    if (wifiScanActive) {
        Serial.println("A Wi-Fi scan is already in progress.");
        return false;
    }

    wifiScanForWizard = forWizard;
    wifiScanActive = true;
    wifiScanStartedMs = millis();
    wifiWizardScanCount = 0;
    // The web UI may already be scanning with the same radio.
    int result = WiFi.scanComplete();
    if (result != -1) result = WiFi.scanNetworks(true);
    if (result == -2) {
        wifiScanActive = false;
        Serial.println("Unable to start Wi-Fi scan.");
        return false;
    }

    Serial.println("Scanning for Wi-Fi networks...");
    return true;
#else
    (void)forWizard;
    Serial.println("Network support is not enabled in this build.");
    return false;
#endif
}

#if NETWORK_ENABLE
static void finishWifiScan(int count) {
    // Store only unique named SSIDs for wizard selection; hidden networks can still be typed manually.
    wifiScanActive = false;
    wifiWizardScanCount = 0;

    Serial.println("--- Wi-Fi scan results ---");
    if (count <= 0) {
        Serial.println("No networks found.");
    } else {
        for (int i = 0; i < count && wifiWizardScanCount < WIFI_WIZARD_MAX_SCAN_RESULTS; i++) {
            String ssid = WiFi.SSID(i);
            if (ssid.length() == 0) continue;

            bool duplicate = false;
            for (uint8_t j = 0; j < wifiWizardScanCount; j++) {
                if (wifiWizardScanSsids[j] == ssid) {
                    duplicate = true;
                    break;
                }
            }
            if (duplicate) continue;

            wifiWizardScanSsids[wifiWizardScanCount] = ssid;
            Serial.print(wifiWizardScanCount + 1);
            Serial.print(": ");
            Serial.print(ssid);
            Serial.print(" (");
            Serial.print(WiFi.RSSI(i));
            Serial.print(" dBm, channel ");
            Serial.print(WiFi.channel(i));
            Serial.println(")");
            wifiWizardScanCount++;
        }
        if (wifiWizardScanCount == 0) {
            Serial.println("No named networks found.");
        }
    }
    Serial.println("-------------------------");
    if (wifiScanForWizard && wifiWizardActive && wifiWizardStep == WIFI_WIZARD_SCAN_WAIT) {
        setWifiWizardStep(WIFI_WIZARD_SSID);
    }
    wifiScanForWizard = false;
}
#endif

static void updateWifiSerialTasks() {
#if NETWORK_ENABLE
    // Called once per serial poll to complete asynchronous Wi-Fi scans.
    if (!wifiScanActive) return;

    int count = WiFi.scanComplete();
    if (count >= 0) {
        finishWifiScan(count);
        return;
    }

    if (count != -1 || millis() - wifiScanStartedMs > 15000) {
        Serial.println(count == -1 ? "Wi-Fi scan timed out." : "Wi-Fi scan failed.");
        wifiScanActive = false;
        if (wifiScanForWizard && wifiWizardActive && wifiWizardStep == WIFI_WIZARD_SCAN_WAIT) {
            setWifiWizardStep(WIFI_WIZARD_SSID);
        }
        wifiScanForWizard = false;
    }
#endif
}

static void handleWifiWizardInput(String input) {
    // Handle one wizard response at a time. Blank input usually means "keep the current/default value" except where a station SSID is required.
    input.trim();

    String lowered = input;
    lowered.toLowerCase();
    if (lowered == "cancel" || lowered == "quit" || lowered == "exit") {
        wifiWizardActive = false;
        wifiWizardStep = WIFI_WIZARD_IDLE;
        Serial.println("Wi-Fi setup wizard cancelled.");
        return;
    }

    bool parsedBool = false;
    uint8_t parsedMode = NETWORK_MODE_STA_AP;
    uint8_t parsedIp[4];

    switch (wifiWizardStep) {
        case WIFI_WIZARD_MODE:
            if (input.length() > 0) {
                if (input == "1") {
                    parsedMode = NETWORK_MODE_STA_AP;
                } else if (input == "2") {
                    parsedMode = NETWORK_MODE_STA;
                } else if (input == "3") {
                    parsedMode = NETWORK_MODE_AP;
                } else if (!parseNetworkMode(input, parsedMode)) {
                    Serial.println("Enter 1, 2, 3, or a mode name.");
                    promptWifiWizardStep();
                    return;
                }
                wifiWizardConfig.mode = parsedMode;
            }
            wifiWizardConfig.enabled = true;
            if (wifiWizardConfig.mode == NETWORK_MODE_STA_AP) {
                wifiWizardConfig.apFallback = true;
            }
            setWizardStepAfterStationConfig();
            break;
        case WIFI_WIZARD_SCAN_CHOICE:
            if (input.length() == 0) {
                parsedBool = wifiWizardScanCount == 0;
            } else if (!parseBoolValue(input, parsedBool)) {
                Serial.println("Enter y or n.");
                promptWifiWizardStep();
                return;
            }
            if (parsedBool) {
                wifiWizardStep = WIFI_WIZARD_SCAN_WAIT;
                if (!startWifiScan(true)) {
                    setWifiWizardStep(WIFI_WIZARD_SSID);
                } else {
                    promptWifiWizardStep();
                }
            } else {
                setWifiWizardStep(WIFI_WIZARD_SSID);
            }
            break;
        case WIFI_WIZARD_SCAN_WAIT:
            Serial.println("Scan is still running. Type 'cancel' to exit, or wait for results.");
            break;
        case WIFI_WIZARD_SSID:
            if (input.length() == 0) {
                if (wifiWizardConfig.ssid[0] == 0) {
                    Serial.println("Station SSID is required for station mode.");
                    promptWifiWizardStep();
                    return;
                }
            } else {
                int selected = 0;
                bool isNumber = parseStrictInt(input, selected) &&
                                selected > 0 &&
                                selected <= wifiWizardScanCount;
                String ssid = isNumber ? wifiWizardScanSsids[selected - 1] : input;
                if (!copyConfigString(wifiWizardConfig.ssid, sizeof(wifiWizardConfig.ssid), ssid, "Station SSID")) {
                    promptWifiWizardStep();
                    return;
                }
                if (isNumber) wifiWizardConfig.hiddenSsid = false;
            }
            setWifiWizardStep(WIFI_WIZARD_HIDDEN);
            break;
        case WIFI_WIZARD_HIDDEN:
            if (input.length() > 0) {
                if (!parseBoolValue(input, parsedBool)) {
                    Serial.println("Enter y or n.");
                    promptWifiWizardStep();
                    return;
                }
                wifiWizardConfig.hiddenSsid = parsedBool;
            }
            setWifiWizardStep(WIFI_WIZARD_PASSWORD);
            break;
        case WIFI_WIZARD_PASSWORD:
            if (input != "-") {
                if (!copyConfigString(wifiWizardConfig.password, sizeof(wifiWizardConfig.password), input, "Station password")) {
                    promptWifiWizardStep();
                    return;
                }
            }
            setWifiWizardStep(WIFI_WIZARD_DHCP);
            break;
        case WIFI_WIZARD_DHCP:
            if (input.length() > 0) {
                if (!parseBoolValue(input, parsedBool)) {
                    Serial.println("Enter y or n.");
                    promptWifiWizardStep();
                    return;
                }
                wifiWizardConfig.dhcp = parsedBool;
            }
            setWizardStepAfterDhcpChoice();
            break;
        case WIFI_WIZARD_STATIC_IP:
            if (input.length() > 0) {
                if (!parseIpv4(input, parsedIp)) {
                    Serial.println("Enter a valid IPv4 address.");
                    promptWifiWizardStep();
                    return;
                }
                memcpy(wifiWizardConfig.staticIp, parsedIp, sizeof(wifiWizardConfig.staticIp));
            }
            setWifiWizardStep(WIFI_WIZARD_GATEWAY);
            break;
        case WIFI_WIZARD_GATEWAY:
            if (input.length() > 0) {
                if (!parseIpv4(input, parsedIp)) {
                    Serial.println("Enter a valid IPv4 address.");
                    promptWifiWizardStep();
                    return;
                }
                memcpy(wifiWizardConfig.gateway, parsedIp, sizeof(wifiWizardConfig.gateway));
            }
            setWifiWizardStep(WIFI_WIZARD_SUBNET);
            break;
        case WIFI_WIZARD_SUBNET:
            if (input.length() > 0) {
                if (!parseIpv4(input, parsedIp)) {
                    Serial.println("Enter a valid IPv4 address.");
                    promptWifiWizardStep();
                    return;
                }
                memcpy(wifiWizardConfig.subnet, parsedIp, sizeof(wifiWizardConfig.subnet));
            }
            setWifiWizardStep(WIFI_WIZARD_DNS);
            break;
        case WIFI_WIZARD_DNS:
            if (input.length() > 0) {
                if (!parseIpv4(input, parsedIp)) {
                    Serial.println("Enter a valid IPv4 address.");
                    promptWifiWizardStep();
                    return;
                }
                memcpy(wifiWizardConfig.dns, parsedIp, sizeof(wifiWizardConfig.dns));
            }
            setWifiWizardStep(WIFI_WIZARD_HOSTNAME);
            break;
        case WIFI_WIZARD_HOSTNAME:
            if (input.length() > 0) {
                if (!copyConfigString(wifiWizardConfig.hostname, sizeof(wifiWizardConfig.hostname), input, "Hostname")) {
                    promptWifiWizardStep();
                    return;
                }
            } else if (wifiWizardConfig.hostname[0] == 0) {
                copyConfigString(wifiWizardConfig.hostname, sizeof(wifiWizardConfig.hostname), NETWORK_DEFAULT_HOSTNAME, "Hostname");
            }
            setWizardStepAfterHostname();
            break;
        case WIFI_WIZARD_AP_FALLBACK:
            if (input.length() > 0) {
                if (!parseBoolValue(input, parsedBool)) {
                    Serial.println("Enter y or n.");
                    promptWifiWizardStep();
                    return;
                }
                wifiWizardConfig.apFallback = parsedBool;
            }
            setWizardStepAfterFallback();
            break;
        case WIFI_WIZARD_AP_SSID:
            if (input.length() > 0) {
                if (!copyConfigString(wifiWizardConfig.apSsid, sizeof(wifiWizardConfig.apSsid), input, "Setup AP SSID")) {
                    promptWifiWizardStep();
                    return;
                }
            } else if (wifiWizardConfig.apSsid[0] == 0) {
                copyConfigString(wifiWizardConfig.apSsid, sizeof(wifiWizardConfig.apSsid), NETWORK_DEFAULT_AP_SSID, "Setup AP SSID");
            }
            setWifiWizardStep(WIFI_WIZARD_AP_PASSWORD);
            break;
        case WIFI_WIZARD_AP_PASSWORD:
            if (input != "-") {
                if (input.length() > 0 && input.length() < 8) {
                    Serial.println("Setup AP password must be at least 8 characters, or blank for open setup AP.");
                    promptWifiWizardStep();
                    return;
                }
                if (!copyConfigString(wifiWizardConfig.apPassword, sizeof(wifiWizardConfig.apPassword), input, "Setup AP password")) {
                    promptWifiWizardStep();
                    return;
                }
            }
            setWifiWizardStep(WIFI_WIZARD_AP_CHANNEL);
            break;
        case WIFI_WIZARD_AP_CHANNEL:
            if (input.length() > 0) {
                int channel = 0;
                if (!parseStrictInt(input, channel)) {
                    Serial.println("AP channel must be 1 through 13.");
                    promptWifiWizardStep();
                    return;
                }
                if (channel < 1 || channel > 13) {
                    Serial.println("AP channel must be 1 through 13.");
                    promptWifiWizardStep();
                    return;
                }
                wifiWizardConfig.apChannel = (uint8_t)channel;
            }
            setWifiWizardStep(WIFI_WIZARD_CONFIRM);
            break;
        case WIFI_WIZARD_CONFIRM:
            if (!parseBoolValue(input, parsedBool)) {
                Serial.println("Enter y to save, or n to cancel.");
                promptWifiWizardStep();
                return;
            }
            if (parsedBool) {
                NetworkConfig& cfg = networkManager.getConfig();
                NetworkConfig previous = cfg;
                cfg = wifiWizardConfig;
                if (!networkManager.save()) {
                    cfg = previous;
                    Serial.println("Network settings save failed.");
                    wifiWizardActive = false;
                    wifiWizardStep = WIFI_WIZARD_IDLE;
                    return;
                }
                networkManager.restart();
                wifiWizardActive = false;
                wifiWizardStep = WIFI_WIZARD_IDLE;
                Serial.println("Network settings saved. Reconnecting with the new configuration.");
            } else {
                wifiWizardActive = false;
                wifiWizardStep = WIFI_WIZARD_IDLE;
                Serial.println("Wi-Fi setup wizard cancelled. No changes saved.");
            }
            break;
        default:
            wifiWizardActive = false;
            wifiWizardStep = WIFI_WIZARD_IDLE;
            break;
    }
}

void initCLI() {
    if (cliInitialized) return;
    
    /*
     * --- Global Settings ---
     * Keep registry names short and script-friendly; help/list expose the keys.
     */
    registry.push_back({ "brightness", 
        []() { return String(settings.get().displayBrightness); },
        [](String v) { settings.get().displayBrightness = (uint8_t)clampInt(v.toInt(), 0, 255); }
    });
    
    registry.push_back({ "ramp", 
        []() { return String(settings.get().rampType); },
        [](String v) { settings.get().rampType = (uint8_t)clampInt(v.toInt(), 0, 1); }
    });
    
    registry.push_back({ "pitch_step", 
        []() { return String(settings.get().pitchStepSize); },
        [](String v) { settings.get().pitchStepSize = clampFloat(v.toFloat(), 0.01, 1.0); }
    });
    
    registry.push_back({ "rev_enc", 
        []() { return String(settings.get().reverseEncoder); },
        [](String v) { settings.get().reverseEncoder = (v == "1" || v == "true"); }
    });
    
    registry.push_back({ "saver_mode", 
        []() { return String(settings.get().screensaverMode); },
        [](String v) { settings.get().screensaverMode = (uint8_t)clampInt(v.toInt(), 0, 2); }
    });

    registry.push_back({ "show_cpu",
        []() { return String(settings.get().showCpuDashboard); },
        [](String v) { settings.get().showCpuDashboard = (v == "1" || v == "true"); }
    });

    registry.push_back({ "show_memory",
        []() { return String(settings.get().showMemoryDashboard); },
        [](String v) { settings.get().showMemoryDashboard = (v == "1" || v == "true"); }
    });

    registry.push_back({ "show_flash",
        []() { return String(settings.get().showFlashDashboard); },
        [](String v) { settings.get().showFlashDashboard = (v == "1" || v == "true"); }
    });

    registry.push_back({ "phase_mode",
        []() { return String(settings.get().phaseMode); },
        [](String v) {
            settings.get().phaseMode = (uint8_t)clampInt(v.toInt(), 1, MAX_PHASE_MODE);
            motor.applySettings();
        }
    });

    registry.push_back({ "motor_topology",
        []() { return String(settings.get().motorTopology); },
        [](String v) {
            settings.get().motorTopology = (uint8_t)clampInt(v.toInt(), MOTOR_TOPOLOGY_CUSTOM, MOTOR_TOPOLOGY_THREE_PHASE);
            motor.applySettings();
        }
    });

#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_3PWM_BRIDGE
    registry.push_back({ "active_braking",
        []() { return String(settings.get().activeBrakingAllowed); },
        [](String v) {
            bool parsed = false;
            if (parseBoolValue(v, parsed)) settings.get().activeBrakingAllowed = parsed;
        }
    });
#endif

    registry.push_back({ "phase_slew",
        []() { return String(settings.get().phaseSlewDegreesPerSecond); },
        [](String v) {
            settings.get().phaseSlewDegreesPerSecond = clampFloat(v.toFloat(), 0.0f, 3600.0f);
            motor.applySettings();
        }
    });

    registry.push_back({ "gain_slew",
        []() { return String(settings.get().gainSlewPercentPerSecond); },
        [](String v) {
            settings.get().gainSlewPercentPerSecond = clampFloat(v.toFloat(), 0.0f, 1000.0f);
            motor.applySettings();
        }
    });

    registry.push_back({ "max_amp",
        []() { return String(settings.get().maxAmplitude); },
        [](String v) { settings.get().maxAmplitude = (uint8_t)clampInt(v.toInt(), 0, 100); }
    });

    registry.push_back({ "vf_blend",
        []() { return String(settings.get().vfBlend); },
        [](String v) { settings.get().vfBlend = (uint8_t)clampInt(v.toInt(), 0, 100); }
    });

    registry.push_back({ "vf_low_freq",
        []() { return String(settings.get().vfLowFreq); },
        [](String v) {
            settings.get().vfLowFreq = clampFloat(v.toFloat(), 0.0f, 50.0f);
            settings.normalize();
        }
    });

    registry.push_back({ "vf_low_level",
        []() { return String(settings.get().vfLowLevel); },
        [](String v) {
            settings.get().vfLowLevel = (uint8_t)clampInt(v.toInt(), 0, 100);
            settings.normalize();
        }
    });

    registry.push_back({ "vf_mid_freq",
        []() { return String(settings.get().vfMidFreq); },
        [](String v) {
            settings.get().vfMidFreq = clampFloat(v.toFloat(), 0.0f, 100.0f);
            settings.normalize();
        }
    });

    registry.push_back({ "vf_mid_level",
        []() { return String(settings.get().vfMidLevel); },
        [](String v) {
            settings.get().vfMidLevel = (uint8_t)clampInt(v.toInt(), 0, 100);
            settings.normalize();
        }
    });

    registry.push_back({ "vf_base_freq",
        []() { return String(settings.get().vfBaseFreq); },
        [](String v) {
            settings.get().vfBaseFreq = clampFloat(v.toFloat(), MIN_OUTPUT_FREQUENCY_HZ, MAX_OUTPUT_FREQUENCY_HZ);
            settings.normalize();
        }
    });

#if CLOSED_LOOP_SPEED_ENABLE
    registry.push_back({ "cl_enable",
        []() { return String(settings.get().closedLoopEnabled); },
        [](String v) {
            bool parsed = false;
            if (parseBoolValue(v, parsed)) {
                settings.get().closedLoopEnabled = parsed;
                motor.applySettings();
            }
        }
    });

    registry.push_back({ "cl_control",
        []() { return String(settings.get().closedLoopControlMode); },
        [](String v) {
            settings.get().closedLoopControlMode = (uint8_t)clampInt(v.toInt(), CLOSED_LOOP_CONTROL_MONITOR, CLOSED_LOOP_CONTROL_CORRECT);
            motor.resetClosedLoop();
        }
    });

    registry.push_back({ "cl_mode",
        []() { return String(settings.get().closedLoopSensorMode); },
        [](String v) {
            settings.get().closedLoopSensorMode = (uint8_t)clampInt(v.toInt(), CLOSED_LOOP_SENSOR_PULSE, CLOSED_LOOP_SENSOR_QUADRATURE);
            motor.applySettings();
        }
    });

    registry.push_back({ "cl_target_rpm",
        []() { return String(settings.get().closedLoopTargetRpm[(uint8_t)motor.getSpeed()], 4); },
        [](String v) {
            settings.get().closedLoopTargetRpm[(uint8_t)motor.getSpeed()] = clampFloat(v.toFloat(), 1.0, 120.0);
            settings.normalize();
            motor.resetClosedLoop();
        }
    });

    registry.push_back({ "cl_counts",
        []() { return String(settings.get().closedLoopCountsPerRev); },
        [](String v) {
            settings.get().closedLoopCountsPerRev = (uint16_t)clampInt(v.toInt(), 1, 20000);
            motor.applySettings();
        }
    });

    registry.push_back({ "cl_edge",
        []() { return String(settings.get().closedLoopPulseEdge); },
        [](String v) {
            settings.get().closedLoopPulseEdge = (uint8_t)clampInt(v.toInt(), CLOSED_LOOP_EDGE_RISING, CLOSED_LOOP_EDGE_CHANGE);
            motor.applySettings();
        }
    });

    registry.push_back({ "cl_quad",
        []() { return String(settings.get().closedLoopQuadratureMode); },
        [](String v) {
            settings.get().closedLoopQuadratureMode = (uint8_t)clampInt(v.toInt(), CLOSED_LOOP_QUAD_X1, CLOSED_LOOP_QUAD_X4);
            motor.applySettings();
        }
    });

    registry.push_back({ "cl_reverse",
        []() { return String(settings.get().closedLoopReverseDirection); },
        [](String v) {
            bool parsed = false;
            if (parseBoolValue(v, parsed)) {
                settings.get().closedLoopReverseDirection = parsed;
                motor.applySettings();
            }
        }
    });

    registry.push_back({ "cl_dir_fault",
        []() { return String(settings.get().closedLoopDirectionFaultAction); },
        [](String v) {
            settings.get().closedLoopDirectionFaultAction = (uint8_t)clampInt(v.toInt(), CLOSED_LOOP_FAULT_IGNORE, CLOSED_LOOP_FAULT_STOP);
            motor.resetClosedLoop();
        }
    });

    registry.push_back({ "cl_debounce_us",
        []() { return String(settings.get().closedLoopDebounceUs); },
        [](String v) {
            settings.get().closedLoopDebounceUs = (uint16_t)clampInt(v.toInt(), 0, 50000);
            motor.applySettings();
        }
    });

    registry.push_back({ "cl_timeout_ms",
        []() { return String(settings.get().closedLoopTimeoutMs); },
        [](String v) {
            settings.get().closedLoopTimeoutMs = (uint16_t)clampInt(v.toInt(), 100, 10000);
            motor.applySettings();
        }
    });

    registry.push_back({ "cl_engage_ms",
        []() { return String(settings.get().closedLoopEngageDelayMs); },
        [](String v) {
            settings.get().closedLoopEngageDelayMs = (uint16_t)clampInt(v.toInt(), 0, 30000);
            motor.resetClosedLoop();
        }
    });

    registry.push_back({ "cl_update_ms",
        []() { return String(settings.get().closedLoopUpdateIntervalMs); },
        [](String v) {
            settings.get().closedLoopUpdateIntervalMs = (uint16_t)clampInt(v.toInt(), 20, 1000);
            motor.applySettings();
        }
    });

    registry.push_back({ "cl_filter",
        []() { return String(settings.get().closedLoopFilterAlpha); },
        [](String v) {
            settings.get().closedLoopFilterAlpha = clampFloat(v.toFloat(), 0.01, 1.0);
            motor.applySettings();
        }
    });

    registry.push_back({ "cl_deadband",
        []() { return String(settings.getCurrentClosedLoopTuning().deadbandRpm); },
        [](String v) { settings.getCurrentClosedLoopTuning().deadbandRpm = clampFloat(v.toFloat(), 0.0, 5.0); }
    });

    registry.push_back({ "cl_lock_tol",
        []() { return String(settings.getCurrentClosedLoopTuning().lockToleranceRpm); },
        [](String v) {
            settings.getCurrentClosedLoopTuning().lockToleranceRpm = clampFloat(v.toFloat(), 0.01, 5.0);
            motor.applySettings();
        }
    });

    registry.push_back({ "cl_lock_ms",
        []() { return String(settings.getCurrentClosedLoopTuning().lockTimeMs); },
        [](String v) {
            settings.getCurrentClosedLoopTuning().lockTimeMs = (uint16_t)clampInt(v.toInt(), 0, 30000);
            motor.applySettings();
        }
    });

    registry.push_back({ "cl_kp",
        []() { return String(settings.getCurrentClosedLoopTuning().kp); },
        [](String v) { settings.getCurrentClosedLoopTuning().kp = clampFloat(v.toFloat(), 0.0, 20.0); }
    });

    registry.push_back({ "cl_ki",
        []() { return String(settings.getCurrentClosedLoopTuning().ki); },
        [](String v) { settings.getCurrentClosedLoopTuning().ki = clampFloat(v.toFloat(), 0.0, 20.0); }
    });

    registry.push_back({ "cl_kd",
        []() { return String(settings.getCurrentClosedLoopTuning().kd); },
        [](String v) { settings.getCurrentClosedLoopTuning().kd = clampFloat(v.toFloat(), 0.0, 20.0); }
    });

    registry.push_back({ "cl_i_limit",
        []() { return String(settings.getCurrentClosedLoopTuning().integralLimitHz); },
        [](String v) { settings.getCurrentClosedLoopTuning().integralLimitHz = clampFloat(v.toFloat(), 0.0, 50.0); }
    });

    registry.push_back({ "cl_corr_limit",
        []() { return String(settings.getCurrentClosedLoopTuning().correctionLimitHz); },
        [](String v) { settings.getCurrentClosedLoopTuning().correctionLimitHz = clampFloat(v.toFloat(), 0.0, 100.0); }
    });

    registry.push_back({ "cl_slew",
        []() { return String(settings.getCurrentClosedLoopTuning().slewLimitHzPerSec); },
        [](String v) { settings.getCurrentClosedLoopTuning().slewLimitHzPerSec = clampFloat(v.toFloat(), 0.0, 100.0); }
    });

    registry.push_back({ "cl_dropout",
        []() { return String(settings.get().closedLoopDropoutAction); },
        [](String v) { settings.get().closedLoopDropoutAction = (uint8_t)clampInt(v.toInt(), CLOSED_LOOP_DROPOUT_OPEN_LOOP, CLOSED_LOOP_DROPOUT_STOP); }
    });

    registry.push_back({ "cl_req_signal",
        []() { return String(settings.get().closedLoopRequireSignalBeforeEngage); },
        [](String v) {
            bool parsed = false;
            if (parseBoolValue(v, parsed)) {
                settings.get().closedLoopRequireSignalBeforeEngage = parsed;
                motor.resetClosedLoop();
            }
        }
    });

    registry.push_back({ "cl_req_near",
        []() { return String(settings.get().closedLoopRequireNearTargetBeforeEngage); },
        [](String v) {
            bool parsed = false;
            if (parseBoolValue(v, parsed)) {
                settings.get().closedLoopRequireNearTargetBeforeEngage = parsed;
                motor.resetClosedLoop();
            }
        }
    });

    registry.push_back({ "cl_engage_tol",
        []() { return String(settings.get().closedLoopEngageToleranceRpm); },
        [](String v) { settings.get().closedLoopEngageToleranceRpm = clampFloat(v.toFloat(), 0.01, 20.0); }
    });

    registry.push_back({ "cl_ramp_mode",
        []() { return String(settings.get().closedLoopRampMode); },
        [](String v) {
            settings.get().closedLoopRampMode = (uint8_t)clampInt(v.toInt(), CLOSED_LOOP_RAMP_DISABLED, CLOSED_LOOP_RAMP_TRACK);
            motor.resetClosedLoop();
        }
    });

    registry.push_back({ "cl_ramp_kp",
        []() { return String(settings.getCurrentClosedLoopTuning().rampKp); },
        [](String v) { settings.getCurrentClosedLoopTuning().rampKp = clampFloat(v.toFloat(), 0.0, 5.0); }
    });

    registry.push_back({ "cl_ramp_limit",
        []() { return String(settings.getCurrentClosedLoopTuning().rampCorrectionLimitHz); },
        [](String v) { settings.getCurrentClosedLoopTuning().rampCorrectionLimitHz = clampFloat(v.toFloat(), 0.0, 20.0); }
    });

    registry.push_back({ "cl_pitch_slew",
        []() { return String(settings.get().closedLoopPitchSlewRpmPerSec); },
        [](String v) {
            settings.get().closedLoopPitchSlewRpmPerSec = clampFloat(v.toFloat(), 0.0, 200.0);
            motor.resetClosedLoop();
        }
    });

    registry.push_back({ "cl_pitch_mode",
        []() { return String(settings.get().closedLoopPitchTargetMode); },
        [](String v) {
            settings.get().closedLoopPitchTargetMode = (uint8_t)clampInt(v.toInt(), CLOSED_LOOP_PITCH_TARGET_FIXED, CLOSED_LOOP_PITCH_TARGET_FOLLOW);
            motor.resetClosedLoop();
        }
    });

    registry.push_back({ "cl_pitch_reset",
        []() { return String(settings.get().closedLoopPitchResetThresholdRpm); },
        [](String v) { settings.get().closedLoopPitchResetThresholdRpm = clampFloat(v.toFloat(), 0.0, 20.0); }
    });

    registry.push_back({ "cl_sat_ms",
        []() { return String(settings.get().closedLoopSaturationTimeMs); },
        [](String v) { settings.get().closedLoopSaturationTimeMs = (uint16_t)clampInt(v.toInt(), 0, 60000); }
    });

    registry.push_back({ "cl_sat_action",
        []() { return String(settings.get().closedLoopSaturationAction); },
        [](String v) { settings.get().closedLoopSaturationAction = (uint8_t)clampInt(v.toInt(), CLOSED_LOOP_FAULT_IGNORE, CLOSED_LOOP_FAULT_STOP); }
    });

    registry.push_back({ "cl_min_rpm",
        []() { return String(settings.get().closedLoopPlausibilityMinRpm); },
        [](String v) {
            settings.get().closedLoopPlausibilityMinRpm = clampFloat(v.toFloat(), 0.0, 120.0);
            settings.normalize();
        }
    });

    registry.push_back({ "cl_max_rpm",
        []() { return String(settings.get().closedLoopPlausibilityMaxRpm); },
        [](String v) {
            settings.get().closedLoopPlausibilityMaxRpm = clampFloat(v.toFloat(), 1.0, 200.0);
            settings.normalize();
        }
    });

    registry.push_back({ "cl_plaus_action",
        []() { return String(settings.get().closedLoopPlausibilityAction); },
        [](String v) { settings.get().closedLoopPlausibilityAction = (uint8_t)clampInt(v.toInt(), CLOSED_LOOP_FAULT_IGNORE, CLOSED_LOOP_FAULT_STOP); }
    });

    registry.push_back({ "cl_lock_timeout",
        []() { return String(settings.get().closedLoopLockTimeoutMs); },
        [](String v) { settings.get().closedLoopLockTimeoutMs = (uint16_t)clampInt(v.toInt(), 0, 60000); }
    });

    registry.push_back({ "cl_lock_action",
        []() { return String(settings.get().closedLoopLockTimeoutAction); },
        [](String v) { settings.get().closedLoopLockTimeoutAction = (uint8_t)clampInt(v.toInt(), CLOSED_LOOP_FAULT_IGNORE, CLOSED_LOOP_FAULT_STOP); }
    });

    registry.push_back({ "cl_amp_recovery",
        []() { return String(settings.get().closedLoopAmpRecoveryMode); },
        [](String v) { settings.get().closedLoopAmpRecoveryMode = (uint8_t)clampInt(v.toInt(), CLOSED_LOOP_AMP_RECOVERY_OFF, CLOSED_LOOP_AMP_RECOVERY_RESTORE); }
    });

    registry.push_back({ "cl_amp_recovery_ms",
        []() { return String(settings.get().closedLoopAmpRecoveryDelayMs); },
        [](String v) { settings.get().closedLoopAmpRecoveryDelayMs = (uint16_t)clampInt(v.toInt(), 0, 30000); }
    });
#endif

#if AMP_MONITOR_ENABLE
    registry.push_back({ "amp_warn",
        []() { return String(settings.get().ampTempWarnC); },
        [](String v) {
            settings.get().ampTempWarnC = clampFloat(v.toFloat(), AMP_TEMP_MIN_C, AMP_TEMP_MAX_C);
            if (settings.get().ampTempShutdownC <= settings.get().ampTempWarnC) {
                settings.get().ampTempShutdownC = settings.get().ampTempWarnC + AMP_TEMP_MIN_SHUTDOWN_MARGIN_C;
            }
            settings.normalize();
        }
    });

    registry.push_back({ "amp_shutdown",
        []() { return String(settings.get().ampTempShutdownC); },
        [](String v) {
            settings.get().ampTempShutdownC = clampFloat(v.toFloat(), AMP_TEMP_MIN_C, AMP_TEMP_MAX_C);
            if (settings.get().ampTempWarnC >= settings.get().ampTempShutdownC) {
                settings.get().ampTempWarnC = settings.get().ampTempShutdownC - AMP_TEMP_MIN_SHUTDOWN_MARGIN_C;
            }
            settings.normalize();
        }
    });
#endif

    registry.push_back({ "smooth_switch",
        []() { return String(settings.get().smoothSwitching); },
        [](String v) { settings.get().smoothSwitching = (v == "1" || v == "true"); }
    });

    registry.push_back({ "switch_ramp",
        []() { return String(settings.get().switchRampDuration); },
        [](String v) { settings.get().switchRampDuration = (uint8_t)clampInt(v.toInt(), 1, 5); }
    });

    registry.push_back({ "brake_mode",
        []() { return String(settings.get().brakeMode); },
        [](String v) { settings.get().brakeMode = (uint8_t)clampInt(v.toInt(), 0, 3); }
    });

    registry.push_back({ "brake_duration",
        []() { return String(settings.get().brakeDuration); },
        [](String v) { settings.get().brakeDuration = clampFloat(v.toFloat(), 0.0, 10.0); }
    });

    registry.push_back({ "brake_pulse_gap",
        []() { return String(settings.get().brakePulseGap); },
        [](String v) { settings.get().brakePulseGap = clampFloat(v.toFloat(), 0.1, 2.0); }
    });

    registry.push_back({ "brake_start_freq",
        []() { return String(settings.get().brakeStartFreq); },
        [](String v) { settings.get().brakeStartFreq = clampFloat(v.toFloat(), 10.0, 200.0); }
    });

    registry.push_back({ "brake_stop_freq",
        []() { return String(settings.get().brakeStopFreq); },
        [](String v) { settings.get().brakeStopFreq = clampFloat(v.toFloat(), 0.0, 50.0); }
    });

    registry.push_back({ "brake_cutoff",
        []() { return String(settings.get().softStopCutoff); },
        [](String v) { settings.get().softStopCutoff = clampFloat(v.toFloat(), 0.0, 50.0); }
    });

#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM && (ENABLE_STANDBY || ENABLE_MUTE_RELAYS)
    registry.push_back({ "relay_active_high",
        []() { return String(settings.get().relayActiveHigh); },
        [](String v) { settings.get().relayActiveHigh = (v == "1" || v == "true"); }
    });
#endif

#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM && ENABLE_MUTE_RELAYS
    registry.push_back({ "relay_delay",
        []() { return String(settings.get().powerOnRelayDelay); },
        [](String v) { settings.get().powerOnRelayDelay = (uint8_t)clampInt(v.toInt(), 0, 10); }
    });
#endif
    
    /*
     * --- Current Speed Settings ---
     * These access the currently active speed only. Scripts that tune all speeds
     * should switch speed first, then set these keys for that speed.
     */
    
    registry.push_back({ "freq", 
        []() { return String(settings.getCurrentSpeedSettings().frequency); },
        [](String v) {
            SpeedSettings& speed = settings.getCurrentSpeedSettings();
            speed.frequency = clampFloat(v.toFloat(), speed.minFrequency, speed.maxFrequency);
            speed.frequency = clampFloat(speed.frequency, MIN_OUTPUT_FREQUENCY_HZ, MAX_OUTPUT_FREQUENCY_HZ);
            motor.applySettings();
        }
    });
    
    registry.push_back({ "phase1", 
        []() { return String(settings.getCurrentSpeedSettings().phaseOffset[0]); },
        [](String v) {
            settings.getCurrentSpeedSettings().phaseOffset[0] = clampFloat(v.toFloat(), -360.0, 360.0);
            motor.applySettings();
        }
    });
    
    registry.push_back({ "phase2", 
        []() { return String(settings.getCurrentSpeedSettings().phaseOffset[1]); },
        [](String v) {
            settings.getCurrentSpeedSettings().phaseOffset[1] = clampFloat(v.toFloat(), -360.0, 360.0);
            motor.applySettings();
        }
    });
    
    registry.push_back({ "phase3", 
        []() { return String(settings.getCurrentSpeedSettings().phaseOffset[2]); },
        [](String v) {
            settings.getCurrentSpeedSettings().phaseOffset[2] = clampFloat(v.toFloat(), -360.0, 360.0);
            motor.applySettings();
        }
    });

    registry.push_back({ "gain1",
        []() { return String(settings.getCurrentSpeedSettings().channelAmplitude[0]); },
        [](String v) {
            settings.getCurrentSpeedSettings().channelAmplitude[0] = (uint8_t)clampInt(v.toInt(), 50, 150);
            motor.applySettings();
        }
    });

    registry.push_back({ "gain2",
        []() { return String(settings.getCurrentSpeedSettings().channelAmplitude[1]); },
        [](String v) {
            settings.getCurrentSpeedSettings().channelAmplitude[1] = (uint8_t)clampInt(v.toInt(), 50, 150);
            motor.applySettings();
        }
    });

    registry.push_back({ "gain3",
        []() { return String(settings.getCurrentSpeedSettings().channelAmplitude[2]); },
        [](String v) {
            settings.getCurrentSpeedSettings().channelAmplitude[2] = (uint8_t)clampInt(v.toInt(), 50, 150);
            motor.applySettings();
        }
    });
    
#if ENABLE_4_CHANNEL_SUPPORT
    registry.push_back({ "phase4",
        []() { return String(settings.getCurrentSpeedSettings().phaseOffset[3]); },
        [](String v) {
            settings.getCurrentSpeedSettings().phaseOffset[3] = clampFloat(v.toFloat(), -360.0, 360.0);
            motor.applySettings();
        }
    });
    registry.push_back({ "gain4",
        []() { return String(settings.getCurrentSpeedSettings().channelAmplitude[3]); },
        [](String v) {
            settings.getCurrentSpeedSettings().channelAmplitude[3] = (uint8_t)clampInt(v.toInt(), 50, 150);
            motor.applySettings();
        }
    });
#endif
    
    registry.push_back({ "soft_start", 
        []() { return String(settings.getCurrentSpeedSettings().softStartDuration); },
        [](String v) { settings.getCurrentSpeedSettings().softStartDuration = clampFloat(v.toFloat(), 0.0, 10.0); }
    });
    
    registry.push_back({ "kick", 
        []() { return String(settings.getCurrentSpeedSettings().startupKick); },
        [](String v) { settings.getCurrentSpeedSettings().startupKick = (uint8_t)clampInt(v.toInt(), 1, 4); }
    });
    
    registry.push_back({ "kick_dur", 
        []() { return String(settings.getCurrentSpeedSettings().startupKickDuration); },
        [](String v) { settings.getCurrentSpeedSettings().startupKickDuration = (uint8_t)clampInt(v.toInt(), 0, 15); }
    });

    registry.push_back({ "filter",
        []() { return String(settings.getCurrentSpeedSettings().filterType); },
        [](String v) {
            settings.getCurrentSpeedSettings().filterType = (uint8_t)clampInt(v.toInt(), 0, 2);
            motor.applySettings();
        }
    });

    registry.push_back({ "reduced_amp",
        []() { return String(settings.getCurrentSpeedSettings().reducedAmplitude); },
        [](String v) { settings.getCurrentSpeedSettings().reducedAmplitude = (uint8_t)clampInt(v.toInt(), 10, 100); }
    });

    registry.push_back({ "amp_delay",
        []() { return String(settings.getCurrentSpeedSettings().amplitudeDelay); },
        [](String v) { settings.getCurrentSpeedSettings().amplitudeDelay = (uint8_t)clampInt(v.toInt(), 0, 60); }
    });
    
    // --- Live Motor State ---
    registry.push_back({ "pitch", 
        []() { return String(motor.getPitchPercent()); },
        [](String v) { motor.setPitch(v.toFloat()); }
    });
    
    cliInitialized = true;
}

void handleSerialCommands() {
    if (!cliInitialized) initCLI();
    // Wi-Fi scan completion is polled even when no new serial line is available.
    updateWifiSerialTasks();
    
    static char inputBuffer[SERIAL_COMMAND_BUFFER_SIZE];
    static size_t inputLength = 0;
    static bool inputOverflow = false;
    static bool inputInvalid = false;
    bool lineReady = false;

    // Even a continuous stream without a newline must leave time for motor and UI polling.
    for (size_t read = 0; read < SERIAL_BYTES_PER_POLL && Serial.available() > 0; read++) {
        int c = Serial.read();
        if (c < 0) break;
        if (c == 0) {
            inputInvalid = true;
            continue;
        }
        if (c == '\r') {
            continue;
        }
        if (c == '\n') {
            inputBuffer[inputLength] = 0;
            lineReady = true;
            break;
        }
        if (inputLength < sizeof(inputBuffer) - 1) {
            inputBuffer[inputLength++] = c;
        } else {
            inputOverflow = true;
        }
    }

    if (!lineReady) return;

    if (inputOverflow || inputInvalid) {
        Serial.println(inputOverflow ? "Serial command too long." : "Serial command contains a NUL byte.");
        inputLength = 0;
        inputOverflow = false;
        inputInvalid = false;
        return;
    }

    String input(inputBuffer);
    inputLength = 0;
    input.trim();

        if (wifiWizardActive && networkManager.isDeviceLocked()) {
            wifiWizardActive = false;
            wifiWizardStep = WIFI_WIZARD_IDLE;
            Serial.println("Wi-Fi setup wizard cancelled because the device locked.");
        }
        if (wifiWizardActive) {
            // While the wizard is active, every line is wizard input until cancel or confirmation.
            handleWifiWizardInput(input);
            return;
        }
        
        if (input.length() == 0) return;

        if ((input.startsWith("ui lock ") || input.startsWith("ui pin ")) &&
            networkManager.isDeviceLocked()) {
            Serial.println("UI locked. Use 'unlock <PIN>' first.");
            return;
        }

        if (input == "lock" || input.startsWith("unlock ") ||
            input.startsWith("ui lock ") || input.startsWith("ui pin ")) {
            handleUiLockCommand(input);
            return;
        }

        if (networkManager.isDeviceLocked() && !isSerialCommandAllowedWhileLocked(input)) {
            Serial.println("UI locked. Use 'unlock <PIN>' first.");
            return;
        }
        
        /*
         * --- Standard Commands ---
         * Action commands are handled before registry keys so short aliases keep
         * working even if a future setting name overlaps.
         */
        if (input == "start") {
            if (motor.isRelayTestMode()) {
                Serial.println("Exit relay test before starting.");
            } else if (motor.getState() == STATE_STOPPING) {
                Serial.println("Start blocked until braking completes.");
            } else if (errorHandler.hasCriticalError()) {
                Serial.println("Start blocked by critical fault. Reboot after correcting the fault.");
            } else {
                motor.start();
                Serial.println(motor.isMoving() ? "Motor start requested." : "Motor could not start.");
            }
        }
        else if (input == "stop") {
            if (motor.isRelayTestMode()) {
                Serial.println("Relay test is active. Use 'relay test off'.");
            } else {
                motor.stop();
                Serial.println(motor.getState() == STATE_STOPPING ? "Motor stop requested." : "Motor is stopped.");
            }
        }
        else if (input.startsWith("speed ")) {
            if (motor.getState() == STATE_STOPPING) {
                Serial.println("Speed change blocked until braking completes.");
                return;
            }
            int s = -1;
            if (!parseStrictInt(input.substring(6), s)) {
            Serial.println("Invalid speed index (0-2).");
                return;
            }
            if (s >= 0 && s <= 2) {
                if (s == SPEED_78 && !settings.get().enable78rpm) {
                    Serial.println("78 RPM is disabled. Enable it before selecting speed 2.");
                    return;
                }
                motor.setSpeed((SpeedMode)s);
                Serial.print("Speed set to ");
                Serial.println(speedName(motor.getSpeed()));
            } else {
            Serial.println("Invalid speed index (0-2).");
            }
        }
        else if (input == "s") {
            if (motor.getState() == STATE_STOPPING) {
                Serial.println("Speed change blocked until braking completes.");
                return;
            }
            motor.cycleSpeed();
        Serial.println("Speed changed.");
        }
        else if (input == "status" || input == "i") {
            printStatus();
        }
        else if (input == "t") {
            if (motor.getState() == STATE_STOPPING) {
                Serial.println("Standby blocked until braking completes.");
                return;
            }
            motor.toggleStandby();
        Serial.println("Standby state changed.");
        }
        else if (input == "p") {
            if (motor.getState() == STATE_STOPPING) {
                Serial.println("Pitch reset blocked until braking completes.");
                return;
            }
            motor.resetPitch();
        Serial.println("Pitch reset.");
        }
        else if (input == "f" || input == "factory reset") {
            Serial.println("Factory reset not started. Type 'factory reset confirm' to erase settings.");
        }
        else if (input == "factory reset confirm") {
            if (safeModeActive) {
                Serial.println("Safe Mode is read-only.");
                return;
            }
            if (motor.isMoving()) {
                Serial.println("Stop the motor before factory reset.");
                return;
            }
        Serial.println("Restoring factory settings...");
            motor.emergencyStop();
            if (!settings.factoryReset()) {
                Serial.println("Factory reset failed.");
                return;
            }
            settings.load();
            motor.endRelayTest();
            motor.applySettings();
#if NETWORK_ENABLE
            if (!networkManager.resetDefaults()) {
                Serial.println("Motor settings reset, but network defaults could not be saved.");
                return;
            }
            networkManager.restart();
#endif
            Serial.println("Factory reset complete.");
        }
        else if (input == "help") {
            printHelp();
        }
        else if (input == "save") {
            settings.save(true, true);
        }
        else if (input == "reboot") {
            Serial.println("Rebooting...");
            Serial.flush();
            hal.watchdogReboot();
        }
        else if (input == "dump settings") {
            printSettingsDump();
        }
        else if (input.startsWith("preset ")) {
            handlePresetCommand(input);
        }
        else if (input == "relay test" || input.startsWith("relay test ")) {
            handleRelayTestCommand(input);
        }
        else if (input == "wifi" || input.startsWith("wifi ")) {
            handleWifiCommand(input);
        }
#if CLOSED_LOOP_SPEED_ENABLE
        else if (input == "cl" || input.startsWith("cl ")) {
            handleClosedLoopCommand(input);
        }
#endif
        else if (input == "brake test start") {
            if (motor.isRelayTestMode()) {
                Serial.println("Exit relay test before starting.");
            } else if (motor.getState() == STATE_STOPPING) {
                Serial.println("Start blocked until braking completes.");
            } else if (errorHandler.hasCriticalError()) {
                Serial.println("Start blocked by critical fault. Reboot after correcting the fault.");
            } else {
                motor.start();
                Serial.println(motor.isMoving() ? "Brake test motor start requested." : "Motor could not start.");
            }
        }
        else if (input == "brake test stop") {
            if (motor.isRunning()) {
                motor.stop();
                Serial.println("Brake stop requested.");
            } else {
                Serial.println("Motor is not running.");
            }
        }
        else if (input == "error dump") {
            errorHandler.dumpLog(Serial);
        }
        else if (input == "error clear") {
            Serial.println(errorHandler.clearLogs() ? "Error log cleared." : "Error log clear failed.");
        }
        else if (input == "diag safety") {
            printSafetyDiagnostic();
        }
        
        /*
         * --- Registry Commands ---
         * Registry setters change RAM only. Users persist changes with save.
         */
        else if (input == "list") {
            Serial.println("--- Settings list ---");
            for (const auto& item : registry) {
                Serial.print(item.name);
                Serial.print(" = ");
                Serial.println(item.get());
            }
            Serial.println("---------------------");
        }
        else if (input.startsWith("set ")) {
            if (motor.getState() == STATE_STOPPING) {
                Serial.println("Setting changes blocked until braking completes.");
                return;
            }
            int firstSpace = input.indexOf(' ');
            int secondSpace = input.indexOf(' ', firstSpace + 1);
            
            if (secondSpace > 0) {
                String key = input.substring(firstSpace + 1, secondSpace);
                String valStr = input.substring(secondSpace + 1);
                
                bool found = false;
                for (const auto& item : registry) {
                    if (item.name == key) {
                        String normalizedValue;
                        const char* expectedType = "value";
                        if (!normalizeSerialSettingValue(key, valStr, normalizedValue, expectedType)) {
                            Serial.print("Invalid value for ");
                            Serial.print(key);
                            Serial.print(". Expected ");
                            Serial.print(expectedType);
                            Serial.println(".");
                            return;
                        }
                        item.set(normalizedValue);
                        Serial.print("Set "); Serial.print(key); Serial.print(" = "); Serial.println(item.get());
                        found = true;
                        break;
                    }
                }
                if (!found) Serial.println("Unknown setting key");
            } else {
                Serial.println("Usage: set <key> <value>");
            }
        }
        else if (input.startsWith("get ")) {
            String key = input.substring(4);
            bool found = false;
            for (const auto& item : registry) {
                if (item.name == key) {
                    Serial.println(item.get());
                    found = true;
                    break;
                }
            }
            if (!found) Serial.println("Unknown setting key");
        }
        
        /*
         * --- Preset Import/Export ---
         * Preset JSON is line-oriented for serial monitor compatibility.
         */
        else if (input.startsWith("export preset ")) {
            uint8_t slot;
            if (!parsePresetSlot(input.substring(14), slot)) return;
            String out;
            if (settings.exportPresetToJSON(slot, out)) {
                Serial.println(out);
            } else {
                Serial.println("Preset export failed.");
            }
        }
        else if (input.startsWith("import preset ")) {
            int firstSpace = input.indexOf(' ', 14);
            if (firstSpace <= 14) {
                Serial.println("Usage: import preset <1-5> <json_string>");
                return;
            }

            uint8_t slot;
            if (!parsePresetSlot(input.substring(14, firstSpace), slot)) return;
            if (settings.importPresetFromJSON(slot, input.substring(firstSpace + 1))) {
                Serial.println("Preset imported.");
            } else {
                Serial.println("Failed to import preset.");
            }
        }
        
        /*
         * --- UI Injection ---
         * Test hooks mirror encoder/button input without requiring hardware.
         */
        else if (input == "j") ui.injectInput(-1, false);
        else if (input == "l") ui.injectInput(1, false);
        else if (input == "k") ui.injectInput(0, true);
        else if (input == "m") ui.enterMenu();
        
        else {
        Serial.println("Unknown command. Type 'help' to list commands.");
        }
}

void printStatus() {
    // Status is intentionally concise enough for repeated serial polling but still includes safety-critical thermal, waveform, and lock state.
    Serial.println("--- TT Control status ---");
    Serial.print("Session: ");
    Serial.println(errorHandler.getSessionId(), HEX);
    Serial.print("State: ");
    Serial.println(motorStateName());
    
    Serial.print("Speed mode: ");
    Serial.println(speedName(motor.getSpeed()));
    
    Serial.print("Frequency: ");
    Serial.print(motor.getCurrentFrequency());
    Serial.println(" Hz");
    
    Serial.print("Pitch: ");
    Serial.print(currentPitchPercent);
    Serial.println("%");

    Serial.print("Brake: ");
    Serial.println(brakeModeName(settings.get().brakeMode));

    Serial.print("Output: ");
    Serial.print(powerStage.backendName());
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_3PWM_BRIDGE
    Serial.print(", driver ");
    Serial.print(powerStage.isEnabled() ? "ENABLED" : powerStage.isEnablePending() ? "PENDING" : "DISABLED");
    Serial.print(", fault ");
    Serial.println(powerStage.hasFault() ? "ASSERTED" : "clear");
    Serial.print("Power stage state: ");
    Serial.println(powerStage.stateName());
    PowerStageMetrics stageMetrics = powerStage.metrics();
    Serial.print("Power stage starts: ");
    Serial.print(stageMetrics.successfulEnables);
    Serial.print("/");
    Serial.print(stageMetrics.enableAttempts);
    Serial.print(", faults ");
    Serial.print(stageMetrics.faultCount);
    Serial.print(" (wake ");
    Serial.print(stageMetrics.wakeFaultCount);
    Serial.print(", running ");
    Serial.print(stageMetrics.runningFaultCount);
    Serial.println(")");
#else
    Serial.print(", DMA ");
    Serial.print(waveform.isDmaRunning() ? "running" : "stopped");
    Serial.print(", sample rate ");
    Serial.print(waveform.getSampleRateHz(), 0);
    Serial.println(" Hz");
#endif
    for (uint8_t channel = 0; channel < settings.get().phaseMode; channel++) {
        Serial.print("Channel "); Serial.print((char)('A' + channel));
        Serial.print(": phase "); Serial.print(waveform.getAppliedPhaseDegrees(channel), 1);
        Serial.print(" deg, gain "); Serial.print(waveform.getAppliedChannelGainPercent(channel), 1);
        Serial.print("%, headroom "); Serial.print(waveform.getModulationHeadroomPercent(channel), 1);
        Serial.print("%, clips "); Serial.println(waveform.getClippingCount(channel));
    }
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_3PWM_BRIDGE
    PowerStageFaultSnapshot fault = powerStage.faultSnapshot();
    if (fault.valid) {
        Serial.print("Last driver fault: "); Serial.print(fault.timestampMs);
        Serial.print(" ms, stage "); Serial.print(fault.originState);
        Serial.print(", motor "); Serial.print(fault.motorState);
        Serial.print(", speed "); Serial.print(fault.speed);
        Serial.print(", "); Serial.print(fault.frequencyHz, 2);
        Serial.print(" Hz, buffer "); Serial.println(fault.bufferFillCount);
    }
#endif

    Serial.print("Motor topology: ");
    Serial.println(settings.get().motorTopology);
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_3PWM_BRIDGE
    Serial.print("Regenerative braking: ");
    Serial.println(settings.get().activeBrakingAllowed ? "bus energy path verified" : "inhibited");
#endif

    Serial.print("UI Lock: ");
    Serial.print(networkManager.isDeviceLockEnabled() ? "ON" : "OFF");
    Serial.print(", State: ");
    Serial.println(networkManager.isDeviceLocked() ? "LOCKED" : "OPEN");

    Serial.print("Display: ");
    Serial.print(displayManager.driverName());
    Serial.print(" via ");
    Serial.print(displayManager.transportName());
    Serial.print(" / ");
    Serial.print(displayManager.wiringProfileName());
    Serial.print(", ");
    Serial.print(displayManager.physicalWidth());
    Serial.print('x');
    Serial.print(displayManager.physicalHeight());
    Serial.print(", ");
    if (!displayManager.capabilities().physicalPanel) {
        Serial.println("headless");
    } else if (!displayManager.isAvailable()) {
        Serial.println("unavailable");
    } else {
        Serial.println(displayManager.isPowered() ? "on" : "sleeping");
    }

#if CLOSED_LOOP_SPEED_ENABLE
    printClosedLoopStatus();
#endif

#if AMP_MONITOR_ENABLE
    Serial.print("Amp temp: ");
    Serial.print(ampMonitor.getTemperatureC(), 1);
    Serial.println(" C");

    Serial.print("Amp thermal: ");
    Serial.println(ampMonitor.isThermalOk() ? "OK" : "TRIPPED");

    Serial.print("Amp warn/shutdown: ");
    Serial.print(settings.get().ampTempWarnC, 1);
    Serial.print("/");
    Serial.print(settings.get().ampTempShutdownC, 1);
    Serial.println(" C");
#endif

    if (networkManager.isAvailable()) {
        Serial.print("Network: ");
        Serial.print(networkManager.statusText());
        String ip = networkManager.ipText();
        if (ip.length() > 0) {
            Serial.print(" ");
            Serial.print(ip);
        }
        Serial.println();
    }

    SystemMetricsSnapshot metrics = systemMonitor.snapshot();
    Serial.print("CPU: Core0 ");
    Serial.print(metrics.core0LoadPercent, 0);
    Serial.print("%, Waveform ");
    Serial.print(metrics.core1LoadPercent, 0);
    Serial.println("%");

    uint32_t lastFillMs = waveform.getLastBufferFillMs();
    Serial.print("Waveform DMA: ");
    Serial.print(waveform.isDmaRunning() ? "RUNNING" : "IDLE");
    Serial.print(", fill age ");
    Serial.print(lastFillMs == 0 ? 0 : (hal.getMillis() - lastFillMs));
    Serial.print("ms, fills ");
    Serial.print(waveform.getBufferFillCount());
    Serial.print(", IRQs ");
    Serial.print(waveform.getDmaIrqCount());
    Serial.print(", desync ");
    Serial.println(waveform.getDmaDesyncCount());

    Serial.print("Heap: ");
    Serial.print(metrics.heapUsedBytes / 1024UL);
    Serial.print("K used, ");
    Serial.print(metrics.heapFreeBytes / 1024UL);
    Serial.print("K free, ");
    Serial.print(metrics.heapTotalBytes / 1024UL);
    Serial.println("K total");

    Serial.print("Flash: sketch ");
    Serial.print(metrics.sketchUsedBytes / 1024UL);
    Serial.print("K/");
    Serial.print(metrics.sketchCapacityBytes / 1024UL);
    Serial.print("K, FS ");
    if (metrics.filesystemMounted) {
        Serial.print(metrics.filesystemUsedBytes / 1024UL);
        Serial.print("K/");
        Serial.print(metrics.filesystemTotalBytes / 1024UL);
        Serial.println("K");
    } else {
        Serial.println("not mounted");
    }
    
    Serial.println("-------------------------");
}

#if CLOSED_LOOP_SPEED_ENABLE
static void printClosedLoopStatus() {
    // Closed-loop status combines sensor health, controller output, and tuning recommendations so a single command is enough for bench diagnosis.
    SpeedFeedbackStatus feedback = speedFeedback.getStatus();

    Serial.print("Closed loop: ");
    Serial.print(settings.get().closedLoopEnabled ? "ON" : "OFF");
    Serial.print(", ");
    Serial.print(closedLoopControlName(settings.get().closedLoopControlMode));
    Serial.print(", ");
    Serial.print(closedLoopSensorName(settings.get().closedLoopSensorMode));
    Serial.print(", controller ");
    Serial.println(motor.isClosedLoopActive() ? "ACTIVE" : "IDLE");

    Serial.print("CL Target/Requested/Ramp: ");
    Serial.print(motor.getClosedLoopTargetRpm(), 4);
    Serial.print(" / ");
    Serial.print(motor.getClosedLoopRequestedTargetRpm(), 4);
    Serial.print(" / ");
    Serial.print(motor.getClosedLoopRampTargetRpm(), 4);
    Serial.println(" RPM");

    Serial.print("CL Pitch Target: ");
    Serial.print(closedLoopPitchTargetName(settings.get().closedLoopPitchTargetMode));
    Serial.print(", reference ");
    Serial.print(motor.getClosedLoopReferenceTargetRpm(), 4);
    Serial.print(" RPM, pitch offset ");
    Serial.print(motor.getClosedLoopPitchOffsetRpm(), 4);
    Serial.println(" RPM");

    Serial.print("CL Measured/Error: ");
    Serial.print(feedback.filteredRpm, 4);
    Serial.print(" / ");
    Serial.print(feedback.rpmError, 4);
    Serial.println(" RPM");

    Serial.print("CL Correction: ");
    Serial.print(motor.getClosedLoopCorrectionHz(), 4);
    Serial.print(" Hz, saturated ");
    Serial.print(motor.isClosedLoopSaturated() ? "YES" : "NO");
    Serial.print(", amp recovery ");
    Serial.println(motor.isClosedLoopAmpRecoveryActive() ? "YES" : "NO");

    Serial.print("CL Signal: ");
    Serial.print(feedback.signalValid ? "VALID" : "LOST");
    Serial.print(", Lock: ");
    Serial.print(feedback.locked ? "YES" : "NO");
    Serial.print(", Direction: ");
    Serial.println(closedLoopDirectionName(feedback.direction));

    Serial.print("CL Pins: A=");
    Serial.print(feedback.pinAHigh ? "H" : "L");
    Serial.print(", B=");
    Serial.print(feedback.pinBHigh ? "H" : "L");
    Serial.print(", Raw Dir: ");
    Serial.println(closedLoopDirectionName(feedback.rawDirection));

    Serial.print("CL Counts: ");
    Serial.print(feedback.count);
    Serial.print(", Delta: ");
    Serial.print(feedback.countDelta);
    Serial.print(", Invalid: ");
    Serial.print(feedback.invalidTransitions);
    Serial.print(", Debounced: ");
    Serial.println(feedback.debouncedTransitions);

    ClosedLoopTuningStatus tuning = motor.getClosedLoopTuningStatus();
    ClosedLoopMetrics metrics = tuning.metrics;
    uint32_t lockPercent = metrics.validSamples > 0 ? (metrics.lockedSamples * 100UL) / metrics.validSamples : 0;
    Serial.print("CL Stability: samples ");
    Serial.print(metrics.validSamples);
    Serial.print(", lock ");
    Serial.print(lockPercent);
    Serial.print("%, avg abs ");
    Serial.print(metrics.averageAbsErrorRpm, 4);
    Serial.print(" RPM, peak ");
    Serial.print(metrics.peakAbsErrorRpm, 4);
    Serial.println(" RPM");
    Serial.print("CL Events: dropouts ");
    Serial.print(metrics.dropoutEvents);
    Serial.print(", saturation ");
    Serial.print(metrics.saturationEvents);
    Serial.print(", direction ");
    Serial.print(metrics.directionFaultEvents);
    Serial.print(", plausibility ");
    Serial.print(metrics.plausibilityEvents);
    Serial.print(", lock timeout ");
    Serial.print(metrics.lockTimeoutEvents);
    Serial.print(", amp recovery ");
    Serial.println(metrics.ampRecoveryEvents);
    Serial.print("CL Tune: ");
    Serial.print(tuning.stepName);
    Serial.print(" - ");
    Serial.println(tuning.recommendation);
    Serial.print("CL Tune Apply: ");
    Serial.println(tuning.canApplyRecommendation ? "available" : "none");
    printClosedLoopHealth();
}

static void printClosedLoopHealth() {
    SpeedFeedbackStatus feedback = speedFeedback.getStatus();

    Serial.print("CL Health: accepted ");
    Serial.print(feedback.acceptedTransitions);
    Serial.print(", total ");
    Serial.print(feedback.totalTransitions);
    Serial.print(", invalid ");
    Serial.print(feedback.invalidTransitionPercent, 2);
    Serial.print("%, debounced ");
    Serial.print(feedback.debouncedTransitionPercent, 2);
    Serial.println("%");

    Serial.print("CL Intervals: last ");
    Serial.print(feedback.lastIntervalUs);
    Serial.print(" us, avg ");
    Serial.print(feedback.averageIntervalUs);
    Serial.print(" us, min/max ");
    Serial.print(feedback.minIntervalUs);
    Serial.print("/");
    Serial.print(feedback.maxIntervalUs);
    Serial.print(" us, jitter ");
    Serial.print(feedback.averageJitterUs);
    Serial.print(" us (");
    Serial.print(feedback.averageJitterPercent, 2);
    Serial.println("%)");
}

static void printClosedLoopTrend() {
    // Trend points are oldest-to-newest from MotorController's ring buffer.
    Serial.println("--- Closed-loop trend ---");
    uint8_t count = motor.getClosedLoopTrendCount();
    if (count == 0) {
        Serial.println("No trend samples yet.");
        Serial.println("-------------------------");
        return;
    }

    for (uint8_t i = 0; i < count; i++) {
        ClosedLoopTrendPoint point;
        if (!motor.getClosedLoopTrendPoint(i, point)) continue;
        Serial.print(i);
        Serial.print(": t=");
        Serial.print(point.sampleTimeMs);
        Serial.print(" target=");
        Serial.print(point.targetRpm, 4);
        Serial.print(" rpm measured=");
        Serial.print(point.measuredRpm, 4);
        Serial.print(" error=");
        Serial.print(point.errorRpm, 4);
        Serial.print(" corr=");
        Serial.print(point.correctionHz, 4);
        Serial.print(" Hz ");
        Serial.print(point.signalValid ? "valid" : "lost");
        Serial.print(" ");
        Serial.println(point.locked ? "locked" : "unlocked");
    }
    Serial.println("-------------------------");
}

static void printClosedLoopSetupStatus() {
    SpeedFeedbackSetupStatus setup = speedFeedback.getSetupStatus();

    Serial.println("--- Closed-loop setup ---");
    Serial.print("Active: ");
    Serial.println(yesNoText(setup.active));
    if (!setup.active) {
        Serial.println("-------------------------");
        return;
    }

    Serial.print("Elapsed: ");
    Serial.print(setup.elapsedMs);
    Serial.println(" ms");
    Serial.print("Count delta: ");
    Serial.println(setup.countDelta);
    Serial.print("Invalid/debounced: ");
    Serial.print(setup.invalidDelta);
    Serial.print("/");
    Serial.println(setup.debouncedDelta);
    Serial.print("Pins: A=");
    Serial.print(setup.pinAHigh ? "H" : "L");
    Serial.print(", B=");
    Serial.println(setup.pinBHigh ? "H" : "L");
    Serial.print("Raw/corrected direction: ");
    Serial.print(closedLoopDirectionName(setup.rawDirection));
    Serial.print(" / ");
    Serial.println(closedLoopDirectionName(setup.correctedDirection));
    Serial.print("Suggested counts/rev: ");
    Serial.println(setup.suggestedCountsPerRev);
    Serial.print("Suggested reverse: ");
    Serial.println(yesNoText(setup.suggestedReverseDirection));
    Serial.println("-------------------------");
}

static void handleClosedLoopCommand(const String& input) {
    // Closed-loop commands are parsed with quoted args for consistency with the Wi-Fi command parser, even though most subcommands are single words.
    String rest = input.length() > 2 ? input.substring(2) : "";
    rest.trim();

    std::vector<String> args;
    if (!parseCommandArgs(rest, args)) {
        Serial.println("Invalid command arguments. Check quotation marks and argument count.");
        return;
    }

    if (args.empty() || args[0] == "help") {
        Serial.println("Closed-loop commands:");
        Serial.println("cl status - show live feedback state");
        Serial.println("cl health - show sensor transition and jitter health");
        Serial.println("cl trend - show recent RPM and correction trend samples");
        Serial.println("cl reset - reset controller and feedback counters");
        Serial.println("cl setup start - capture one manual platter revolution");
        Serial.println("cl setup status - show captured count and direction");
        Serial.println("cl setup apply - apply suggested counts/rev and reverse direction");
        Serial.println("cl setup stop - cancel setup capture");
        Serial.println("cl tune start - start guided closed-loop tuning");
        Serial.println("cl tune next - advance tuning step");
        Serial.println("cl tune apply - apply the current safe tuning suggestion");
        Serial.println("cl tune status - show tuning guidance and stability metrics");
        Serial.println("cl tune suggest - show current tuning recommendation");
        Serial.println("cl tune stop - stop guided tuning");
        Serial.println("cl calibrate preview|apply|save - use stable average correction to tune base frequency");
        return;
    }

    String command = args[0];
    command.toLowerCase();

    if (command == "status") {
        printClosedLoopStatus();
        return;
    }

    if (command == "health") {
        printClosedLoopHealth();
        return;
    }

    if (command == "trend") {
        printClosedLoopTrend();
        return;
    }

    if (command == "reset") {
        motor.resetClosedLoop();
        Serial.println("Closed-loop controller reset.");
        return;
    }

    if (command == "calibrate") {
        String calibrationCommand = args.size() >= 2 ? args[1] : "preview";
        calibrationCommand.toLowerCase();
        char message[128];
        if (calibrationCommand == "preview") {
            float currentHz;
            float proposedHz;
            float correctionHz;
            motor.getBaseFrequencyCalibration(currentHz, proposedHz, correctionHz, message, sizeof(message));
            Serial.println(message);
        } else if (calibrationCommand == "apply" || calibrationCommand == "save") {
            if (!motor.applyBaseFrequencyCalibration(message, sizeof(message))) {
                Serial.println(message);
                return;
            }
            Serial.println(message);
            if (calibrationCommand == "save") {
                Serial.println(settings.save(true, true) ? "Base frequency saved." : "Base frequency save failed.");
            }
        } else {
            Serial.println("Usage: cl calibrate preview|apply|save");
        }
        return;
    }

    if (command == "tune") {
        String tuneCommand = args.size() >= 2 ? args[1] : "status";
        tuneCommand.toLowerCase();

        if (tuneCommand == "start") {
            motor.beginClosedLoopTuning();
            Serial.println("Closed-loop tuning started.");
        } else if (tuneCommand == "next") {
            motor.advanceClosedLoopTuning();
            Serial.println("Closed-loop tuning advanced.");
        } else if (tuneCommand == "apply") {
            char applied[120];
            bool changed = motor.applyClosedLoopTuningSuggestion(applied, sizeof(applied));
            Serial.println(applied);
            if (!changed) {
                return;
            }
        } else if (tuneCommand == "stop" || tuneCommand == "cancel") {
            motor.cancelClosedLoopTuning();
            Serial.println("Closed-loop tuning stopped.");
        } else if (tuneCommand != "status" && tuneCommand != "suggest") {
            Serial.println("Unknown tune command. Use start, next, apply, status, suggest, or stop.");
            return;
        }

        ClosedLoopTuningStatus tuning = motor.getClosedLoopTuningStatus();
        ClosedLoopMetrics metrics = tuning.metrics;
        uint32_t lockPercent = metrics.validSamples > 0 ? (metrics.lockedSamples * 100UL) / metrics.validSamples : 0;
        Serial.print("Tune step: ");
        Serial.println(tuning.stepName);
        if (tuneCommand != "suggest") {
            Serial.print("Instruction: ");
            Serial.println(tuning.instruction);
        }
        Serial.print("Recommendation: ");
        Serial.println(tuning.recommendation);
        if (tuneCommand != "suggest") {
            Serial.print("Metrics: samples ");
            Serial.print(metrics.validSamples);
            Serial.print(", lock ");
            Serial.print(lockPercent);
            Serial.print("%, avg abs ");
            Serial.print(metrics.averageAbsErrorRpm, 4);
            Serial.print(" RPM, peak ");
            Serial.print(metrics.peakAbsErrorRpm, 4);
            Serial.println(" RPM");
        }
        return;
    }

    if (command != "setup") {
        Serial.println("Unknown closed-loop command. Type 'cl help'.");
        return;
    }

    if (args.size() < 2) {
        printClosedLoopSetupStatus();
        return;
    }

    String setupCommand = args[1];
    setupCommand.toLowerCase();

    if (setupCommand == "start") {
        speedFeedback.beginSetupCapture();
        Serial.println("Closed-loop setup capture started. Rotate the platter exactly one revolution, then run 'cl setup status'.");
    } else if (setupCommand == "status") {
        printClosedLoopSetupStatus();
    } else if (setupCommand == "apply") {
        SpeedFeedbackSetupStatus setup = speedFeedback.getSetupStatus();
        if (!setup.active || setup.suggestedCountsPerRev == 0) {
            Serial.println("No setup capture is ready to apply.");
            return;
        }

        settings.get().closedLoopCountsPerRev = setup.suggestedCountsPerRev;
        if (settings.get().closedLoopSensorMode == CLOSED_LOOP_SENSOR_QUADRATURE) {
            settings.get().closedLoopReverseDirection = setup.suggestedReverseDirection;
        }
        speedFeedback.cancelSetupCapture();
        settings.normalize();
        motor.applySettings();
        Serial.print("Applied counts/rev ");
        Serial.print(settings.get().closedLoopCountsPerRev);
        if (settings.get().closedLoopSensorMode == CLOSED_LOOP_SENSOR_QUADRATURE) {
            Serial.print(", reverse ");
            Serial.print(yesNoText(settings.get().closedLoopReverseDirection));
        }
        Serial.println(".");
    } else if (setupCommand == "stop" || setupCommand == "cancel") {
        speedFeedback.cancelSetupCapture();
        Serial.println("Closed-loop setup capture stopped.");
    } else {
        Serial.println("Unknown setup command. Use start, status, apply, or stop.");
    }
}
#endif

static void printSafetyDiagnostic() {
    // Dry-run only: verifies configuration ranges and reports what action commands would do without touching relays, PWM, or motor state.
    bool ok = true;
    GlobalSettings& g = settings.get();

    Serial.println("--- Safety diagnostic (dry run) ---");
    Serial.println("No motor, relay, or PWM outputs changed.");

    printDiagCheck("settings schema matches firmware", g.schemaVersion == SETTINGS_SCHEMA_VERSION, ok);
    printDiagCheck("phase mode is within compiled support", g.phaseMode >= PHASE_1 && g.phaseMode <= MAX_PHASE_MODE, ok);
    printDiagCheck("motor topology is valid", g.motorTopology <= MOTOR_TOPOLOGY_THREE_PHASE, ok);
    printDiagCheck("power-stage fault input is clear", !powerStage.hasFault(), ok);
    printDiagCheck("maximum amplitude is within 0-100%", g.maxAmplitude <= 100, ok);
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM && ENABLE_MUTE_RELAYS
    printDiagCheck("relay power-on delay is within 0-10 seconds", g.powerOnRelayDelay <= 10, ok);
#endif
    printDiagCheck("brake mode is valid", g.brakeMode <= BRAKE_SOFT_STOP, ok);
    printDiagCheck("brake duration is within 0-10 seconds", g.brakeDuration >= 0.0 && g.brakeDuration <= 10.0, ok);
    for (uint8_t speed = 0; speed < 3; speed++) {
        for (uint8_t channel = 0; channel < 4; channel++) {
            bool gainOk = g.speeds[speed].channelAmplitude[channel] >= 50 &&
                g.speeds[speed].channelAmplitude[channel] <= 150;
            char label[64];
            snprintf(label, sizeof(label), "speed %u channel %u gain is within 50-150%%", speed, channel + 1);
            printDiagCheck(label, gainOk, ok);
        }
    }
    printDiagCheck("amplifier thermal thresholds are ordered",
        g.ampTempWarnC >= AMP_TEMP_MIN_C &&
        g.ampTempShutdownC <= AMP_TEMP_MAX_C &&
        g.ampTempShutdownC >= g.ampTempWarnC + AMP_TEMP_MIN_SHUTDOWN_MARGIN_C,
        ok);
#if CLOSED_LOOP_SPEED_ENABLE
    printDiagCheck("closed-loop control mode is valid",
        g.closedLoopControlMode <= CLOSED_LOOP_CONTROL_CORRECT,
        ok);
    printDiagCheck("closed-loop sensor mode is valid",
        g.closedLoopSensorMode <= CLOSED_LOOP_SENSOR_QUADRATURE,
        ok);
    printDiagCheck("closed-loop counts per revolution is positive",
        g.closedLoopCountsPerRev >= 1,
        ok);
    printDiagCheck("closed-loop update timing is within range",
        g.closedLoopUpdateIntervalMs >= 20 && g.closedLoopUpdateIntervalMs <= 1000,
        ok);
    printDiagCheck("closed-loop ramp tracking settings are valid",
        g.closedLoopRampMode <= CLOSED_LOOP_RAMP_TRACK,
        ok);
    printDiagCheck("closed-loop pitch target mode is valid",
        g.closedLoopPitchTargetMode <= CLOSED_LOOP_PITCH_TARGET_FOLLOW,
        ok);
    for (uint8_t i = 0; i < 3; i++) {
        ClosedLoopSpeedTuning& t = g.closedLoopTuning[i];
        char label[48];
        snprintf(label, sizeof(label), "closed-loop %s tuning is valid", speedName((SpeedMode)i));
        printDiagCheck(label,
            t.deadbandRpm >= 0.0f &&
            t.lockToleranceRpm >= 0.01f &&
            t.kp >= 0.0f &&
            t.ki >= 0.0f &&
            t.kd >= 0.0f &&
            t.integralLimitHz >= 0.0f &&
            t.correctionLimitHz >= 0.0f &&
            t.slewLimitHzPerSec >= 0.0f &&
            t.rampKp >= 0.0f &&
            t.rampCorrectionLimitHz >= 0.0f,
            ok);
    }
    printDiagCheck("closed-loop plausibility range is ordered",
        g.closedLoopPlausibilityMinRpm <= g.closedLoopPlausibilityMaxRpm,
        ok);
    printDiagCheck("closed-loop fault actions are valid",
        g.closedLoopSaturationAction <= CLOSED_LOOP_FAULT_STOP &&
        g.closedLoopPlausibilityAction <= CLOSED_LOOP_FAULT_STOP &&
        g.closedLoopLockTimeoutAction <= CLOSED_LOOP_FAULT_STOP,
        ok);
    printDiagCheck("closed-loop amplitude recovery mode is valid",
        g.closedLoopAmpRecoveryMode <= CLOSED_LOOP_AMP_RECOVERY_RESTORE,
        ok);
#endif

    for (uint8_t i = 0; i < 3; i++) {
        SpeedSettings& s = g.speeds[i];
        bool speedOk =
            s.minFrequency >= MIN_OUTPUT_FREQUENCY_HZ &&
            s.maxFrequency <= MAX_OUTPUT_FREQUENCY_HZ &&
            s.minFrequency <= s.maxFrequency &&
            s.frequency >= s.minFrequency &&
            s.frequency <= s.maxFrequency &&
            s.reducedAmplitude >= 10 &&
            s.reducedAmplitude <= 100 &&
            s.startupKick >= 1 &&
            s.startupKick <= 4 &&
            s.filterType <= FILTER_FIR &&
            s.firProfile <= FIR_AGGRESSIVE;
        Serial.print("Speed ");
        Serial.print(i + 1);
        Serial.print(": ");
        printDiagCheck(speedName((SpeedMode)i), speedOk, ok);
    }

    Serial.println("Simulated command outcomes:");
    Serial.print("start: ");
    if (motor.isRelayTestMode()) {
        Serial.println("blocked until relay test exits");
    } else if (motor.isRunning()) {
        Serial.println("no-op; motor is already running or starting");
    } else {
        Serial.print("would enter STARTING");
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_3PWM_BRIDGE
        if (motor.isStandby()) Serial.print(" after leaving logical standby");
#else
        if (motor.isStandby()) Serial.print(" after waking standby relay");
#endif
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM && ENABLE_MUTE_RELAYS
        if (g.muteRelayLinkStartStop) Serial.print(", then request staggered unmute");
#endif
        Serial.println();
    }

    Serial.print("stop: ");
    if (motor.isRelayTestMode()) {
        Serial.println("blocked until relay test exits");
    } else if (motor.getState() == STATE_STOPPED || motor.getState() == STATE_STANDBY) {
        Serial.println("no-op; motor is not running");
    } else {
        Serial.print("would enter BRAKING using ");
        Serial.println(brakeModeName(g.brakeMode));
    }

#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_3PWM_BRIDGE
    Serial.print("emergencyStop: would disable the bridge and waveform, then enter ");
#else
    Serial.print("emergencyStop: would clear relay test, de-energize relays, disable waveform, then enter ");
#endif
    Serial.println(ENABLE_STANDBY ? "STANDBY" : "STOPPED");
    if (ENABLE_STANDBY) {
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_3PWM_BRIDGE
        Serial.println("standby: would disable the bridge and waveform, then enter logical STANDBY");
#else
        Serial.println("standby: would mute relays, disable waveform, drop standby relay, enter STANDBY");
#endif
    } else {
        Serial.println("standby: disabled at compile time");
    }

    Serial.print("Critical error latch: ");
    Serial.println(errorHandler.hasCriticalError() ? "SET" : "clear");

    Serial.print("Overall: ");
    Serial.println(ok ? "PASS" : "FAIL");
    Serial.println("-------------------------------");
}

void printHelp() {
    if (!cliInitialized) initCLI();
    
    Serial.println("Available commands:");
    Serial.println("start, stop, t (standby)");
    Serial.println("speed <0-2>, s (cycle)");
    Serial.println("status, p (reset pitch)");
    Serial.println("list - list all settings");
    Serial.println("set <key> <val> - set a setting");
    Serial.println("get <key> - read a setting");
    Serial.println("save, reboot, dump settings");
    Serial.println("lock, unlock <PIN>, ui lock <on|off>, ui pin <PIN>");
    Serial.println("preset list|load <1-5>|save <1-5>");
    Serial.println("export preset <1-5> - print JSON");
    Serial.println("import preset <1-5> <json> - import JSON");
    Serial.println("brake test start|stop");
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM && (ENABLE_STANDBY || ENABLE_MUTE_RELAYS)
    Serial.println("relay test <0-N|off>");
#endif
#if CLOSED_LOOP_SPEED_ENABLE
    Serial.println("cl status|reset|help");
    Serial.println("cl setup start|status|apply|stop");
    Serial.println("cl health|trend");
    Serial.println("cl tune start|next|apply|status|suggest|stop");
#endif
    Serial.println("diag safety - dry-run safety diagnostic");
    Serial.println("wifi help|status|wizard|scan|connect");
    Serial.println("error dump, error clear");
    Serial.println("f | factory reset - request factory-reset confirmation");
    Serial.println("factory reset confirm - erase settings and restore defaults");
}

static void printWifiHelp() {
    // Keep Wi-Fi help separate from the main help so the common command list stays compact.
    Serial.println("Wi-Fi commands:");
    Serial.println("wifi status - show current network state");
    Serial.println("wifi config - show saved network configuration");
    Serial.println("wifi wizard - start guided serial setup");
    Serial.println("wifi scan - list nearby networks");
    Serial.println("wifi connect <ssid> [password] - save station credentials and reconnect");
    Serial.println("wifi set enabled <on|off>");
    Serial.println("wifi set mode <ap|sta|sta_ap>");
    Serial.println("wifi set standby <network|eco>");
    Serial.println("wifi set ssid <ssid>");
    Serial.println("wifi set hidden <on|off>");
    Serial.println("wifi set password <password>");
    Serial.println("wifi set hostname <name>");
    Serial.println("wifi set dhcp <on|off>");
    Serial.println("wifi set static <ip> <gateway> <subnet> <dns>");
    Serial.println("wifi set fallback <on|off>");
    Serial.println("wifi set ap_ssid <ssid>");
    Serial.println("wifi set ap_password <password>");
    Serial.println("wifi set ap_channel <1-13>");
    Serial.println("wifi set device_lock <on|off>");
    Serial.println("wifi set web_pin <PIN>");
    Serial.println("wifi clear password|ap_password|ssid");
    Serial.println("wifi apply - save staged settings and reconnect");
    Serial.println("wifi reset - restore network defaults and reconnect");
    Serial.println("Printable special characters are accepted; use quotes for spaces.");
}

static void printWifiStatus() {
    Serial.println("--- Network status ---");
    Serial.print("Available: ");
    Serial.println(yesNoText(networkManager.isAvailable()));
    if (!networkManager.isAvailable()) {
        Serial.println("Network support is not enabled in this build.");
        Serial.println("----------------------");
        return;
    }

    const NetworkConfig& cfg = networkManager.getConfig();
    Serial.print("Enabled: ");
    Serial.println(onOffText(cfg.enabled));
    Serial.print("Mode: ");
    Serial.println(networkManager.modeText());
    Serial.print("Standby: ");
    Serial.println(networkStandbyModeName(cfg.standbyMode));
    Serial.print("Device UI lock: ");
    Serial.print(onOffText(cfg.deviceLockEnabled));
    Serial.print(", state ");
    Serial.println(networkManager.isDeviceLocked() ? "LOCKED" : "OPEN");
    Serial.print("Status: ");
    Serial.println(networkManager.statusText());
    Serial.print("Eco standby suspended: ");
    Serial.println(yesNoText(networkManager.isEcoStandbySuspended()));
    Serial.print("Station configured: ");
    Serial.println(cfg.ssid[0] ? cfg.ssid : "(none)");
    Serial.print("Hidden SSID: ");
    Serial.println(yesNoText(cfg.hiddenSsid));
    Serial.print("Active SSID: ");
    Serial.println(networkManager.ssidText().length() ? networkManager.ssidText() : "(none)");
    Serial.print("Connected: ");
    Serial.println(yesNoText(networkManager.isConnected()));
    Serial.print("Station IP: ");
    Serial.println(networkManager.stationIpText().length() ? networkManager.stationIpText() : "(none)");
    Serial.print("Setup AP active: ");
    Serial.println(yesNoText(networkManager.isApActive()));
    Serial.print("Setup AP IP: ");
    Serial.println(networkManager.apIpText().length() ? networkManager.apIpText() : "(none)");
    Serial.print("Setup AP clients: ");
    Serial.println(networkManager.connectedClientCount());
    Serial.print("MAC: ");
    Serial.println(networkManager.macText().length() ? networkManager.macText() : "(unknown)");
    if (networkManager.isConnected()) {
        Serial.print("RSSI: ");
        Serial.print(networkManager.rssi());
        Serial.println(" dBm");
    }
    Serial.println("----------------------");
}

static void markWifiConfigUpdated() {
    // Wi-Fi set/clear commands stage changes in RAM. apply/save persists and restarts services.
    Serial.println("Network configuration updated. Use 'wifi apply' to save and reconnect.");
}

static bool requireWifiAvailable() {
    if (safeModeActive) {
        Serial.println("Wi-Fi is disabled in Safe Mode.");
        return false;
    }
    if (networkManager.isAvailable()) return true;
    Serial.println("Network support is not enabled in this build.");
    return false;
}

static void handleWifiSetCommand(const std::vector<String>& args) {
    // Direct Wi-Fi setters edit the live config object but do not restart Wi-Fi until wifi apply/save is run.
    if (args.size() < 3) {
        Serial.println("Usage: wifi set <key> <value>");
        return;
    }

    String key = args[1];
    key.toLowerCase();
    if (key != "static" && args.size() != 3) {
        Serial.println("Quote values containing spaces.");
        return;
    }

    NetworkConfig& cfg = networkManager.getConfig();
    bool parsedBool = false;
    uint8_t parsedMode = NETWORK_MODE_AP;
    uint8_t parsedStandbyMode = NETWORK_STANDBY_NETWORK;
    uint8_t parsedIp[4];
    uint8_t parsedGateway[4];
    uint8_t parsedSubnet[4];
    uint8_t parsedDns[4];

    if (key == "enabled") {
        if (!parseBoolValue(args[2], parsedBool)) {
            Serial.println("Use on/off, yes/no, or true/false.");
            return;
        }
        cfg.enabled = parsedBool;
        markWifiConfigUpdated();
    } else if (key == "mode") {
        if (!parseNetworkMode(args[2], parsedMode)) {
            Serial.println("Mode must be ap, sta, or sta_ap.");
            return;
        }
        cfg.mode = parsedMode;
        if (cfg.mode == NETWORK_MODE_STA_AP) cfg.apFallback = true;
        markWifiConfigUpdated();
    } else if (key == "standby" || key == "standby_mode") {
        if (!parseNetworkStandbyMode(args[2], parsedStandbyMode)) {
            Serial.println("Standby mode must be network or eco.");
            return;
        }
        cfg.standbyMode = parsedStandbyMode;
        markWifiConfigUpdated();
    } else if (key == "ssid") {
        if (!copyConfigString(cfg.ssid, sizeof(cfg.ssid), args[2], "Station SSID")) return;
        markWifiConfigUpdated();
    } else if (key == "hidden" || key == "hidden_ssid") {
        if (!parseBoolValue(args[2], parsedBool)) {
            Serial.println("Use on/off, yes/no, or true/false.");
            return;
        }
        cfg.hiddenSsid = parsedBool;
        markWifiConfigUpdated();
    } else if (key == "password") {
        if (!copyConfigString(cfg.password, sizeof(cfg.password), args[2], "Station password")) return;
        markWifiConfigUpdated();
    } else if (key == "hostname" || key == "host") {
        if (!copyConfigString(cfg.hostname, sizeof(cfg.hostname), args[2], "Hostname")) return;
        markWifiConfigUpdated();
    } else if (key == "dhcp") {
        if (!parseBoolValue(args[2], parsedBool)) {
            Serial.println("Use on/off, yes/no, or true/false.");
            return;
        }
        cfg.dhcp = parsedBool;
        markWifiConfigUpdated();
    } else if (key == "static") {
        if (args.size() < 6) {
            Serial.println("Usage: wifi set static <ip> <gateway> <subnet> <dns>");
            return;
        }
        if (!parseIpv4(args[2], parsedIp) ||
            !parseIpv4(args[3], parsedGateway) ||
            !parseIpv4(args[4], parsedSubnet) ||
            !parseIpv4(args[5], parsedDns)) {
            Serial.println("Enter valid IPv4 addresses.");
            return;
        }
        memcpy(cfg.staticIp, parsedIp, sizeof(cfg.staticIp));
        memcpy(cfg.gateway, parsedGateway, sizeof(cfg.gateway));
        memcpy(cfg.subnet, parsedSubnet, sizeof(cfg.subnet));
        memcpy(cfg.dns, parsedDns, sizeof(cfg.dns));
        cfg.dhcp = false;
        markWifiConfigUpdated();
    } else if (key == "ip" || key == "static_ip") {
        if (!parseIpv4(args[2], parsedIp)) {
            Serial.println("Enter a valid IPv4 address.");
            return;
        }
        memcpy(cfg.staticIp, parsedIp, sizeof(cfg.staticIp));
        cfg.dhcp = false;
        markWifiConfigUpdated();
    } else if (key == "gateway") {
        if (!parseIpv4(args[2], parsedIp)) {
            Serial.println("Enter a valid IPv4 address.");
            return;
        }
        memcpy(cfg.gateway, parsedIp, sizeof(cfg.gateway));
        cfg.dhcp = false;
        markWifiConfigUpdated();
    } else if (key == "subnet") {
        if (!parseIpv4(args[2], parsedIp)) {
            Serial.println("Enter a valid IPv4 address.");
            return;
        }
        memcpy(cfg.subnet, parsedIp, sizeof(cfg.subnet));
        cfg.dhcp = false;
        markWifiConfigUpdated();
    } else if (key == "dns") {
        if (!parseIpv4(args[2], parsedIp)) {
            Serial.println("Enter a valid IPv4 address.");
            return;
        }
        memcpy(cfg.dns, parsedIp, sizeof(cfg.dns));
        cfg.dhcp = false;
        markWifiConfigUpdated();
    } else if (key == "fallback" || key == "ap_fallback") {
        if (!parseBoolValue(args[2], parsedBool)) {
            Serial.println("Use on/off, yes/no, or true/false.");
            return;
        }
        cfg.apFallback = parsedBool;
        markWifiConfigUpdated();
    } else if (key == "ap_ssid") {
        if (!copyConfigString(cfg.apSsid, sizeof(cfg.apSsid), args[2], "Setup AP SSID")) return;
        markWifiConfigUpdated();
    } else if (key == "ap_password") {
        if (args[2].length() > 0 && args[2].length() < 8) {
            Serial.println("Setup AP password must be at least 8 characters, or blank for open setup AP.");
            return;
        }
        if (!copyConfigString(cfg.apPassword, sizeof(cfg.apPassword), args[2], "Setup AP password")) return;
        markWifiConfigUpdated();
    } else if (key == "ap_channel") {
        int channel = 0;
        if (!parseStrictInt(args[2], channel)) {
            Serial.println("AP channel must be 1 through 13.");
            return;
        }
        if (channel < 1 || channel > 13) {
            Serial.println("AP channel must be 1 through 13.");
            return;
        }
        cfg.apChannel = (uint8_t)channel;
        markWifiConfigUpdated();
    } else if (key == "read_only" || key == "readonly") {
        if (!parseBoolValue(args[2], parsedBool)) {
            Serial.println("Use on/off, yes/no, or true/false.");
            return;
        }
        cfg.readOnlyMode = parsedBool;
        markWifiConfigUpdated();
    } else if (key == "device_lock" || key == "ui_lock") {
        if (!parseBoolValue(args[2], parsedBool)) {
            Serial.println("Use on/off, yes/no, or true/false.");
            return;
        }
        networkManager.setDeviceLockEnabled(parsedBool);
        markWifiConfigUpdated();
    } else if (key == "web_pin") {
        if (args[2].length() == 0 || !networkManager.setWebPin(args[2].c_str())) {
            Serial.print("Web PIN must be 4-");
            Serial.print(NETWORK_WEB_PIN_MAX);
            Serial.println(" characters.");
            return;
        }
        markWifiConfigUpdated();
    } else {
        Serial.println("Unknown Wi-Fi setting. Type 'wifi help'.");
    }
}

static void handleWifiClearCommand(const std::vector<String>& args) {
    if (args.size() < 2) {
        Serial.println("Usage: wifi clear password|ap_password|ssid");
        return;
    }

    String key = args[1];
    key.toLowerCase();
    NetworkConfig& cfg = networkManager.getConfig();

    if (key == "password") {
        cfg.password[0] = 0;
        markWifiConfigUpdated();
    } else if (key == "ap_password") {
        cfg.apPassword[0] = 0;
        markWifiConfigUpdated();
    } else if (key == "ssid") {
        cfg.ssid[0] = 0;
        markWifiConfigUpdated();
    } else {
        Serial.println("Usage: wifi clear password|ap_password|ssid");
    }
}

static void handleWifiConnectCommand(const std::vector<String>& args) {
    // Convenience path for the common case: save station credentials and keep setup AP fallback enabled so recovery remains possible.
    if (args.size() < 2 || args.size() > 3 || args[1].length() == 0) {
        Serial.println("Usage: wifi connect <ssid> [password]");
        return;
    }

    NetworkConfig& live = networkManager.getConfig();
    NetworkConfig cfg = live;
    if (!copyConfigString(cfg.ssid, sizeof(cfg.ssid), args[1], "Station SSID")) return;
    String password = args.size() >= 3 ? args[2] : "";
    if (!copyConfigString(cfg.password, sizeof(cfg.password), password, "Station password")) return;

    cfg.enabled = true;
    cfg.mode = NETWORK_MODE_STA_AP;
    cfg.dhcp = true;
    cfg.apFallback = true;
    cfg.hiddenSsid = false;
    if (cfg.hostname[0] == 0) {
        copyConfigString(cfg.hostname, sizeof(cfg.hostname), NETWORK_DEFAULT_HOSTNAME, "Hostname");
    }
    if (cfg.apSsid[0] == 0) {
        copyConfigString(cfg.apSsid, sizeof(cfg.apSsid), NETWORK_DEFAULT_AP_SSID, "Setup AP SSID");
    }
    if (cfg.apChannel < 1 || cfg.apChannel > 13) {
        cfg.apChannel = NETWORK_DEFAULT_AP_CHANNEL;
    }

    NetworkConfig previous = live;
    live = cfg;
    if (!networkManager.save()) {
        live = previous;
        Serial.println("Station credential save failed.");
        return;
    }
    networkManager.restart();
    Serial.println("Station credentials saved. Reconnecting in Station + setup AP mode.");
}

static void handleWifiCommand(const String& input) {
    // Strip the leading "wifi" token and parse the rest with quote support.
    String rest = input.length() > 4 ? input.substring(5) : "";
    rest.trim();

    std::vector<String> args;
    if (!parseCommandArgs(rest, args)) {
        Serial.println("Invalid command arguments. Check quotation marks and argument count.");
        return;
    }

    if (args.empty()) {
        printWifiHelp();
        return;
    }

    String command = args[0];
    command.toLowerCase();

    if (command == "help") {
        printWifiHelp();
        return;
    }

    if (command == "status") {
        printWifiStatus();
        return;
    }

    if (!requireWifiAvailable()) return;

    if (command == "config") {
        Serial.println("--- Network configuration ---");
        printWifiConfigSummary(networkManager.getConfig());
        Serial.println("-----------------------------");
    } else if (command == "wizard" || command == "setup") {
        startWifiWizard();
    } else if (command == "scan") {
        startWifiScan(false);
    } else if (command == "connect") {
        handleWifiConnectCommand(args);
    } else if (command == "set") {
        handleWifiSetCommand(args);
    } else if (command == "clear") {
        handleWifiClearCommand(args);
    } else if (command == "apply" || command == "save") {
        if (!networkManager.save()) {
            Serial.println("Network settings save failed.");
            return;
        }
        networkManager.restart();
        Serial.println("Network settings saved. Reconnecting.");
    } else if (command == "restart" || command == "reconnect") {
        networkManager.restart();
        Serial.println("Network services restarted.");
    } else if (command == "reset" || command == "defaults") {
        if (!networkManager.resetDefaults()) {
            Serial.println("Network reset failed.");
            return;
        }
        networkManager.restart();
        Serial.println("Network defaults restored. Network services restarted.");
    } else {
        Serial.println("Unknown Wi-Fi command. Type 'wifi help'.");
    }
}

static void printPresetList() {
    // Lists preset directory names stored in the active GlobalSettings struct.
    Serial.println("--- Presets ---");
    for (int i = 0; i < MAX_PRESET_SLOTS; i++) {
        Serial.print(i + 1);
        Serial.print(": ");
        Serial.println(settings.getPresetName(i));
    }
}

static void printSettingsDump() {
    // Dump is human-readable rather than machine JSON; use export preset for a serial-safe structured payload.
    GlobalSettings& g = settings.get();

    Serial.println("--- Settings dump ---");
    Serial.print("Schema: "); Serial.println(g.schemaVersion);
    Serial.print("Phase mode: "); Serial.println(g.phaseMode);
    Serial.print("Motor topology: "); Serial.println(g.motorTopology);
    Serial.print("Output backend: "); Serial.println(powerStage.backendName());
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_3PWM_BRIDGE
    Serial.print("Regenerative braking: "); Serial.println(g.activeBrakingAllowed ? "Bus energy path verified" : "Inhibited");
#endif
    Serial.print("Phase slew: "); Serial.print(g.phaseSlewDegreesPerSecond); Serial.println(" deg/s");
    Serial.print("Gain slew: "); Serial.print(g.gainSlewPercentPerSecond); Serial.println(" %/s");
    Serial.print("Max amp: "); Serial.print(g.maxAmplitude); Serial.println("%");
    Serial.print("Ramp type: "); Serial.println(rampTypeName(g.rampType));
    Serial.print("Smooth switch: "); Serial.println(g.smoothSwitching ? "ON" : "OFF");
    Serial.print("Brake mode: "); Serial.println(brakeModeName(g.brakeMode));
    Serial.print("Brake duration: "); Serial.print(g.brakeDuration); Serial.println("s");
#if AMP_MONITOR_ENABLE
    Serial.print("Amp warn: "); Serial.print(g.ampTempWarnC); Serial.println("C");
    Serial.print("Amp shutdown: "); Serial.print(g.ampTempShutdownC); Serial.println("C");
#endif
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM && (ENABLE_STANDBY || ENABLE_MUTE_RELAYS)
    Serial.print("Relay active high: "); Serial.println(g.relayActiveHigh ? "YES" : "NO");
#endif
    Serial.print("Boot speed: "); Serial.println(g.bootSpeed);
    Serial.print("Runtime: "); Serial.print(settings.getTotalRuntime()); Serial.println("s");
#if CLOSED_LOOP_SPEED_ENABLE
    Serial.print("Closed loop: ");
    Serial.print(g.closedLoopEnabled ? "ON, " : "OFF, ");
    Serial.print(closedLoopControlName(g.closedLoopControlMode));
    Serial.print(", ");
    Serial.print(closedLoopSensorName(g.closedLoopSensorMode));
    Serial.print(", counts/rev ");
    Serial.println(g.closedLoopCountsPerRev);
    Serial.print("Closed-loop engage: require signal ");
    Serial.print(yesNoText(g.closedLoopRequireSignalBeforeEngage));
    Serial.print(", require near ");
    Serial.print(yesNoText(g.closedLoopRequireNearTargetBeforeEngage));
    Serial.print(", tolerance ");
    Serial.print(g.closedLoopEngageToleranceRpm);
    Serial.println(" RPM");
    Serial.print("Closed-loop ramp mode: ");
    Serial.println(closedLoopRampName(g.closedLoopRampMode));
    for (uint8_t i = 0; i < 3; i++) {
        ClosedLoopSpeedTuning& t = g.closedLoopTuning[i];
        Serial.print("Closed loop ");
        Serial.print(speedName((SpeedMode)i));
        Serial.print(": Kp ");
        Serial.print(t.kp);
        Serial.print(", Ki ");
        Serial.print(t.ki);
        Serial.print(", Kd ");
        Serial.print(t.kd);
        Serial.print(", limit ");
        Serial.print(t.correctionLimitHz);
        Serial.print("Hz, ramp Kp ");
        Serial.print(t.rampKp);
        Serial.print(", ramp limit ");
        Serial.print(t.rampCorrectionLimitHz);
        Serial.println("Hz");
    }
    Serial.print("Closed-loop pitch target: slew ");
    Serial.print(g.closedLoopPitchSlewRpmPerSec);
    Serial.print(" RPM/s, reset ");
    Serial.print(g.closedLoopPitchResetThresholdRpm);
    Serial.println(" RPM");
    Serial.print("Closed-loop pitch mode: ");
    Serial.println(closedLoopPitchTargetName(g.closedLoopPitchTargetMode));
    Serial.print("Closed-loop faults: dropout ");
    Serial.print(closedLoopDropoutName(g.closedLoopDropoutAction));
    Serial.print(", saturation ");
    Serial.print(g.closedLoopSaturationTimeMs);
    Serial.print("ms ");
    Serial.print(closedLoopFaultActionName(g.closedLoopSaturationAction));
    Serial.print(", plausibility ");
    Serial.print(g.closedLoopPlausibilityMinRpm);
    Serial.print("-");
    Serial.print(g.closedLoopPlausibilityMaxRpm);
    Serial.print(" RPM ");
    Serial.println(closedLoopFaultActionName(g.closedLoopPlausibilityAction));
    Serial.print("Closed-loop lock: timeout ");
    Serial.print(g.closedLoopLockTimeoutMs);
    Serial.print("ms ");
    Serial.print(closedLoopFaultActionName(g.closedLoopLockTimeoutAction));
    Serial.print(", amp recovery ");
    Serial.print(closedLoopAmpRecoveryName(g.closedLoopAmpRecoveryMode));
    Serial.print(" after ");
    Serial.print(g.closedLoopAmpRecoveryDelayMs);
    Serial.println("ms");
#endif

    for (int i = 0; i < 3; i++) {
        SpeedSettings& s = g.speeds[i];
        Serial.print("Speed ");
        Serial.print(i);
        Serial.print(" ");
        Serial.print(speedName((SpeedMode)i));
        Serial.print(": ");
        Serial.print(s.frequency);
        Serial.print("Hz, ");
        Serial.print(s.reducedAmplitude);
        Serial.print("% amp, filter ");
        Serial.println(filterName(s.filterType));
    }
    Serial.println("---------------------");
}

static void handlePresetCommand(const String& input) {
    // Short preset commands operate on one-based user slots.
    if (input == "preset list") {
        printPresetList();
        return;
    }

    if (input.startsWith("preset load ")) {
        if (motor.getState() == STATE_STOPPING) {
            Serial.println("Preset load blocked until braking completes.");
            return;
        }
        uint8_t slot;
        if (!parsePresetSlot(input.substring(12), slot)) return;
        if (settings.loadPreset(slot)) {
            motor.applySettings();
            Serial.println("Preset loaded. Use 'save' to make it the boot settings.");
        } else {
            Serial.println("Preset load failed.");
        }
        return;
    }

    if (input.startsWith("preset save ")) {
        uint8_t slot;
        if (!parsePresetSlot(input.substring(12), slot)) return;
        Serial.println(settings.savePreset(slot) ? "Preset saved." : "Preset save failed.");
        return;
    }

    Serial.println("Usage: preset list|load <1-5>|save <1-5>");
}

static void handleRelayTestCommand(const String& input) {
    // Relay test energizes exactly one stage at a time and refuses to start while the motor is in motion.
    uint8_t stageCount = motor.getRelayTestStageCount();
    if (stageCount == 0) {
        Serial.println("Relay test is not available in this output configuration.");
        return;
    }

    String arg = "";
    if (input.length() > 10) {
        arg = input.substring(10);
        arg.trim();
    }

    if (arg == "off") {
        motor.endRelayTest();
        Serial.println("Relay test off.");
        return;
    }

    int stage = -1;
    parseStrictInt(arg, stage);

    if (stage < 0 || stage >= stageCount) {
        Serial.print("Usage: relay test <0-");
        Serial.print(stageCount - 1);
        Serial.println("|off>");
        return;
    }

    if (!motor.isRelayTestMode() && !motor.beginRelayTest()) {
        Serial.println(errorHandler.hasCriticalError() ?
            "Relay test blocked by critical fault. Reboot after correcting the fault." :
            "Stop motor before relay test.");
        return;
    }

    motor.setRelayTestStage((uint8_t)stage);
    Serial.print("Relay test stage ");
    Serial.println(stage);
}
