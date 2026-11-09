/*
 * TT Control, advanced sinusoidal control of multi-phase turntable motors
 * Created by Ashley Cox at The Blind Man’s Workshop
 * https://theblindmansworkshop.com
 * No part of this code may be used or reproduced for commercial purposes without written permission and contractual agreement
 * All external libraries and frameworks are the property of their respective authors and governed by their respective licenses
 */

#ifndef INPUT_H
#define INPUT_H

#include <Arduino.h>
#include "config.h"

// Abstracted UI events. InputManager converts hardware edges/clicks into these high-level actions so UI code does not know about debounce or quadrature.
enum InputEvent {
    EVT_NONE,
    EVT_NAV_UP,      // Encoder Right (Clockwise)
    EVT_NAV_DOWN,    // Encoder Left (Counter-Clockwise)
    EVT_SELECT,      // Short Press
    EVT_BACK,        // Long Press
    EVT_EXIT,        // Very Long Press
    EVT_DOUBLE_CLICK // Double Click
};

/**
 * @brief Manages physical input devices (Encoder, Buttons).
 * 
 * Handles main encoder quadrature, optional pitch encoder, optional discrete
 * buttons, acceleration, button debounce, click timing, and serial-test input
 * injection. It owns input timing only; UI decides what each event means.
 */
class InputManager {
public:
    InputManager();
    void begin();
    void update();
    
    // Check for pending high-level events (consumes the event)
    InputEvent getEvent();
    
    // Get raw encoder delta for value editing (consumes the delta)
    int getEncoderDelta();
    
    // Get pitch encoder delta (consumes the delta)
    int getPitchDelta();
    
    // Check if main button is currently held down
    bool isButtonDown() { return _btnPressed; }
    void consumeButtonPress();
    
    // Injection for Serial/Testing
    void injectDelta(int delta);
    void injectButton(bool pressed);

    // Global Button Accessors (Debounced)
    bool isSpeedButtonPressed();
    bool isStartStopPressed();
    bool isStandbyPressed();

private:
    // GPIO ISRs count transitions while the Core 0 loop is busy.
    volatile int _mainEncoderTicks;
    volatile int _pitchEncoderTicks;
    
    int _encDelta; // Accumulated delta since last read
    uint32_t _lastEncTime;
    int _encAccel;
    
    // Pitch Encoder State
    int _pitchDelta;
    uint32_t _lastPitchTime;
    int _pitchAccel;
    
    // Button State. Clicks are resolved after the double-click window expires so a short press is not emitted prematurely.
    bool _btnPressed;
    bool _buttonPressConsumed;
    uint32_t _btnPressTime;
    bool _waitingForDoubleClick;
    uint32_t _doubleClickTimer;
    int _clickCount;
    
    struct DebouncedButton {
        bool stableHigh = true;
        bool rawHigh = true;
        uint32_t rawSince = 0;

        void begin(int pin);
        bool pressed(int pin);
    };

    DebouncedButton _speedButton;
    DebouncedButton _startStopButton;
    DebouncedButton _standbyButton;

    static void isrEncoder();
    static void isrPitchEncoder();

    // Event Queue (Single item buffer). The UI polls frequently, so one pending semantic event is enough and avoids dynamic allocation.
    InputEvent _pendingEvent;
    
    // Injection State
    int _injectedDelta;
    
};

#endif // INPUT_H
