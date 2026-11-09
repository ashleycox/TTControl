/*
 * TT Control, advanced sinusoidal control of multi-phase turntable motors
 * Created by Ashley Cox at The Blind Man’s Workshop
 * https://theblindmansworkshop.com
 * No part of this code may be used or reproduced for commercial purposes without written permission and contractual agreement
 * All external libraries and frameworks are the property of their respective authors and governed by their respective licenses
 */

#include "error_handler.h"
#include "ui.h"
#include "settings.h"
#include "motor.h"
#include "globals.h"
#include <algorithm>

extern UserInterface ui;

ErrorHandler errorHandler;

namespace {
constexpr char CURRENT_LOG[] = "/error.log";
constexpr char PREVIOUS_LOG[] = "/error.bak";
constexpr size_t MAX_LOG_SIZE = 10240;
constexpr size_t MAX_LOG_LINE = 200;
}

ErrorHandler::ErrorHandler() {
    _criticalError = false;
    _criticalCode = ERR_NONE;
    _criticalMessage[0] = 0;
    _sessionId = 0;
}

void ErrorHandler::begin() {
    // Filesystem initialization is handled by Settings before ErrorHandler starts.
    if (_sessionId == 0) {
        _sessionId = rp2040.hwrand32();
        if (_sessionId == 0) _sessionId = micros() ^ (uint32_t)(uintptr_t)this;
    }
}

void ErrorHandler::logEvent(ErrorCode code, const char* message) {
    begin();
    if (!message) message = "Unspecified fault";
    // logEvent is for informational boot/runtime entries. It does not trigger UI alerts or motor actions.
    if (SERIAL_MONITOR_ENABLE) {
        Serial.print("ERROR ");
        Serial.print(code);
        Serial.print(": ");
        Serial.println(message);
    }

    logToFile(code, message);
}

void ErrorHandler::report(ErrorCode code, const char* message, bool critical) {
    if (!message) message = critical ? "Critical fault" : "Unspecified fault";
    if (critical) {
        // Stop outputs before doing file/UI work so safety action is not delayed by flash or display operations.
        _criticalError = true;
        _criticalCode = code;
        snprintf(_criticalMessage, sizeof(_criticalMessage), "%s", message);
        motor.emergencyStop();
    }
    
    // 1. Log to Serial Console and persistent file
    logEvent(code, message);
    
    // 2. Display visual alert on UI
    if (settings.get().errorDisplayEnabled) {
        // Critical errors stay longer (10s) vs warnings (3s) -> Now Configurable
        uint32_t duration = settings.get().errorDisplayDuration * 1000;
        if (critical && duration < 10000) duration = 10000; // Force min 10s for critical
        ui.showError(message, duration, critical);
    }
}

void ErrorHandler::logToFile(ErrorCode code, const char* message) {
    // Safe Mode is a read-only recovery boot. Keep serial diagnostics available without changing flash contents.
    if (safeModeActive) return;

    char line[MAX_LOG_LINE];
    int length = snprintf(line, sizeof(line), "%08lx,%lu,%d,%.159s\n",
                          (unsigned long)_sessionId, (unsigned long)hal.getMillis(), code, message);
    if (length <= 0 || (size_t)length >= sizeof(line)) return;

    File f = LittleFS.open(CURRENT_LOG, "r");
    if (f) {
        size_t size = f.size();
        f.close();
        // LittleFS can atomically replace the previous log. If rotation
        // fails, stop appending to avoid exhausting the partition.
        if (size + (size_t)length > MAX_LOG_SIZE &&
            !LittleFS.rename(CURRENT_LOG, PREVIOUS_LOG)) return;
    }

    f = LittleFS.open(CURRENT_LOG, "a");
    if (f) {
        f.write((const uint8_t*)line, length);
        f.close();
    }
}

bool ErrorHandler::clearLogs() {
    if (safeModeActive) return false;
    bool currentRemoved = !LittleFS.exists(CURRENT_LOG) || LittleFS.remove(CURRENT_LOG);
    bool backupRemoved = !LittleFS.exists(PREVIOUS_LOG) || LittleFS.remove(PREVIOUS_LOG);
    return currentRemoved && backupRemoved;
}

void ErrorHandler::dumpLog(Stream& out) {
    bool found = false;
    for (const char* path : {PREVIOUS_LOG, CURRENT_LOG}) {
        File f = LittleFS.open(path, "r");
        if (!f) continue;
        found = true;
        uint8_t buffer[128];
        while (f.available()) {
            size_t count = f.read(buffer, sizeof(buffer));
            if (count == 0 || count > sizeof(buffer) || out.write(buffer, count) != count) break;
        }
        f.close();
    }
    if (!found) out.println("No log file.");
}

void ErrorHandler::getLogLines(std::vector<String>& lines, int maxLines) {
    if (maxLines <= 0 || lines.size() >= (size_t)maxLines) return;

    // Keep the newest entries from both files in a ring, then put them
    // in chronological order for callers. Never wait for a missing newline.
    const size_t start = lines.size();
    const size_t limit = maxLines - start;
    size_t next = 0;
    for (const char* path : {PREVIOUS_LOG, CURRENT_LOG}) {
        File f = LittleFS.open(path, "r");
        if (!f) continue;
        char line[MAX_LOG_LINE];
        size_t length = 0;
        uint8_t buffer[128];
        while (f.available()) {
            size_t count = f.read(buffer, sizeof(buffer));
            if (count == 0 || count > sizeof(buffer)) break;
            for (size_t i = 0; i < count; i++) {
                char c = buffer[i];
                if (c == '\n') {
                    if (length > 0 && length < sizeof(line)) {
                        if (line[length - 1] == '\r') length--;
                        line[length] = '\0';
                        if (lines.size() < (size_t)maxLines) lines.emplace_back(line);
                        else lines[start + next] = line;
                        next = (next + 1) % limit;
                    }
                    length = 0;
                } else if (length < sizeof(line)) {
                    line[length++] = c;
                }
            }
        }
        f.close();
    }
    if (lines.size() == (size_t)maxLines) {
        std::rotate(lines.begin() + start, lines.begin() + start + next, lines.end());
    }
}
