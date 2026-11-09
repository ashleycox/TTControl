/*
 * TT Control, advanced sinusoidal control of multi-phase turntable motors
 * Created by Ashley Cox at The Blind Man’s Workshop
 * https://theblindmansworkshop.com
 * No part of this code may be used or reproduced for commercial purposes without written permission and contractual agreement
 * All external libraries and frameworks are the property of their respective authors and governed by their respective licenses
 */

#include "input.h"
#include "hal.h"
#include "globals.h"
#include "settings.h"

InputManager* _inputInstance = nullptr;

InputManager::InputManager() {
    _encDelta = 0;
    _lastEncTime = 0;
    _encAccel = 0;

    _pitchDelta = 0;
    _lastPitchTime = 0;
    _pitchAccel = 0;

    _btnPressed = false;
    _buttonPressConsumed = false;
    _btnPressTime = 0;
    _waitingForDoubleClick = false;
    _doubleClickTimer = 0;
    _clickCount = 0;

    _mainEncoderTicks = 0;
    _pitchEncoderTicks = 0;
    _inputInstance = this;

    _pendingEvent = EVT_NONE;
    
    _injectedDelta = 0;
}

void InputManager::begin() {
    // Main encoder and button are always present. Optional controls are compiled in only when their feature flags are enabled.
    hal.setPinMode(PIN_ENC_MAIN_CLK, INPUT_PULLUP);
    hal.setPinMode(PIN_ENC_MAIN_DT, INPUT_PULLUP);
    hal.setPinMode(PIN_ENC_MAIN_SW, INPUT_PULLUP);
    // A button held through boot, including the Safe Mode gesture, is not a click.
    _btnPressed = hal.digitalRead(PIN_ENC_MAIN_SW) == LOW;
    _buttonPressConsumed = _btnPressed;

    // Main encoder uses an interrupt on CLK so UI polling can stay responsive even when the display draw takes a little time.
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_MAIN_CLK), isrEncoder, CHANGE);

    if (SPEED_BUTTON_ENABLE) _speedButton.begin(PIN_BTN_SPEED);
    if (START_STOP_BUTTON_ENABLE) _startStopButton.begin(PIN_BTN_START_STOP);
    if (STANDBY_BUTTON_ENABLE) _standbyButton.begin(PIN_BTN_STANDBY);

    #if PITCH_CONTROL_ENABLE
    hal.setPinMode(PIN_ENC_PITCH_CLK, INPUT_PULLUP);
    hal.setPinMode(PIN_ENC_PITCH_DT, INPUT_PULLUP);
    hal.setPinMode(PIN_ENC_PITCH_SW, INPUT_PULLUP); // Optional switch
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_PITCH_CLK), isrPitchEncoder, CHANGE);
    #endif
}

void InputManager::isrEncoder() {
    if (!_inputInstance) return;

    // Simple quadrature decode on CLK changes. Keep the ISR tiny: no Serial, display, settings, or heap work.
    int clk = digitalRead(PIN_ENC_MAIN_CLK);
    int dt = digitalRead(PIN_ENC_MAIN_DT);

    _inputInstance->_mainEncoderTicks += clk != dt ? 1 : -1;
}

void InputManager::isrPitchEncoder() {
#if PITCH_CONTROL_ENABLE
    if (!_inputInstance) return;
    int clk = digitalRead(PIN_ENC_PITCH_CLK);
    int dt = digitalRead(PIN_ENC_PITCH_DT);
    _inputInstance->_pitchEncoderTicks += clk != dt ? 1 : -1;
#endif
}

void InputManager::update() {
    uint32_t now = hal.getMillis();

    noInterrupts();
    int delta = _mainEncoderTicks;
    _mainEncoderTicks = 0;
#if PITCH_CONTROL_ENABLE
    int pDelta = _pitchEncoderTicks;
    _pitchEncoderTicks = 0;
#endif
    interrupts();

    // Handle input injection from serial tests using the same path as hardware movement, including reverse direction and acceleration.
    if (_injectedDelta != 0) {
        delta += _injectedDelta;
        _injectedDelta = 0;
    }

    if (settings.get().reverseEncoder) {
        delta = -delta;
    }

    /*
     * --- Acceleration Logic ---
     * Fast rotation increases edit speed while single clicks remain fine-grained.
     */
    if (delta != 0) {
        if (now - _lastEncTime < 50) { // Fast rotation threshold
            if (_encAccel < 6) _encAccel++;
            if (_encAccel > 5) delta *= 5;
            else if (_encAccel > 2) delta *= 2;
        } else {
            _encAccel = 0;
        }
        _lastEncTime = now;

        _encDelta += delta; // Accumulate for value editing

        // Navigation gets one semantic direction event while value editing can consume the accumulated raw delta.
        if (delta > 0) _pendingEvent = EVT_NAV_UP;
        else if (delta < 0) _pendingEvent = EVT_NAV_DOWN;
    }

    // --- Pitch Encoder Reading ---
    #if PITCH_CONTROL_ENABLE
    if (pDelta != 0) {
        // Pitch gets gentler acceleration than menu editing because small pitch changes are musically/mechanically meaningful.
        if (now - _lastPitchTime < 30) {
             if (_pitchAccel < 6) _pitchAccel++;
             if (_pitchAccel > 5) pDelta *= 2; // Only 2x for pitch
        } else {
            _pitchAccel = 0;
        }
        _lastPitchTime = now;
        _pitchDelta += pDelta;
    }
    #endif

    // --- Button Handling ---
    bool btnState = (hal.digitalRead(PIN_ENC_MAIN_SW) == LOW);

    // Debounce state is local static because there is one main button instance.
    static uint32_t lastBtnChange = 0;
    static bool lastBtnState = false;
    if (btnState != lastBtnState) {
        lastBtnChange = now;
        lastBtnState = btnState;
    }

    if (now - lastBtnChange > 20) { // Stable state
        if (btnState && !_btnPressed) {
            // Press Start
            _btnPressed = true;
            _buttonPressConsumed = false;
            _btnPressTime = now;
        } else if (!btnState && _btnPressed) {
            // Press Release
            _btnPressed = false;
            uint32_t duration = now - _btnPressTime;

            if (_buttonPressConsumed) return;

            if (duration > 5000) {
                _pendingEvent = EVT_EXIT; // Very Long Press (>5s)
            } else if (duration > 3000) {
                _pendingEvent = EVT_BACK; // Long Press (>3s)
            } else {
                // Short Press - Check for double click
                if (currentMotorState == STATE_RUNNING || currentMotorState == STATE_STARTING) {
                    // A running motor must stop on release without waiting for the menu double-click window.
                    _waitingForDoubleClick = false;
                    _clickCount = 0;
                    _pendingEvent = EVT_SELECT;
                } else if (_waitingForDoubleClick) {
                    _clickCount++;
                } else {
                    _waitingForDoubleClick = true;
                    _doubleClickTimer = now;
                    _clickCount = 1;
                }
            }
        }
    }

    // Resolve the click only after the double-click window expires.
    if (_waitingForDoubleClick && (now - _doubleClickTimer > 400)) {
        _waitingForDoubleClick = false;
        if (_clickCount == 2) {
            _pendingEvent = EVT_DOUBLE_CLICK;
        } else {
            _pendingEvent = EVT_SELECT; // Single Click confirmed
        }
    }
}

void InputManager::consumeButtonPress() {
    _buttonPressConsumed = true;
    _waitingForDoubleClick = false;
    _clickCount = 0;
}

InputEvent InputManager::getEvent() {
    InputEvent e = _pendingEvent;
    _pendingEvent = EVT_NONE;
    return e;
}

int InputManager::getEncoderDelta() {
    int d = _encDelta;
    _encDelta = 0; // Consume delta
    return d;
}

int InputManager::getPitchDelta() {
    int d = _pitchDelta;
    _pitchDelta = 0;
    return d;
}

void InputManager::injectDelta(int delta) {
    _injectedDelta += delta;
}

void InputManager::injectButton(bool pressed) {
    // Serial injection only needs to simulate a confirmed select event today.
    if (pressed) _pendingEvent = EVT_SELECT;
}


void InputManager::DebouncedButton::begin(int pin) {
    hal.setPinMode(pin, INPUT_PULLUP);
    stableHigh = rawHigh = hal.digitalRead(pin) == HIGH;
    rawSince = millis();
}

bool InputManager::DebouncedButton::pressed(int pin) {
    const bool reading = hal.digitalRead(pin) == HIGH;
    const uint32_t now = millis();
    if (reading != rawHigh) {
        rawHigh = reading;
        rawSince = now;
    }
    if (rawHigh == stableHigh || now - rawSince < 20) return false;
    stableHigh = rawHigh;
    return !stableHigh;
}

bool InputManager::isSpeedButtonPressed() {
    return SPEED_BUTTON_ENABLE && _speedButton.pressed(PIN_BTN_SPEED);
}

bool InputManager::isStartStopPressed() {
    return START_STOP_BUTTON_ENABLE && _startStopButton.pressed(PIN_BTN_START_STOP);
}

bool InputManager::isStandbyPressed() {
    return STANDBY_BUTTON_ENABLE && _standbyButton.pressed(PIN_BTN_STANDBY);
}
