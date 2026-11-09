/*
 * TT Control, advanced sinusoidal control of multi-phase turntable motors
 * Created by Ashley Cox at The Blind Man’s Workshop
 * https://theblindmansworkshop.com
 * No part of this code may be used or reproduced for commercial purposes without written permission and contractual agreement
 * All external libraries and frameworks are the property of their respective authors and governed by their respective licenses
 */

#include "waveform.h"
#include "hal.h"
#include "system_monitor.h"
#include "settings.h"
#include <math.h>
#include <hardware/sync.h>

// Global pointer for ISR access. Only one WaveformGenerator exists in this sketch, so a static thunk is simpler than passing context through the IRQ API.
static WaveformGenerator* _waveformInstance = nullptr;
static const uint16_t PWM_WRAP_VALUE = 1023;
static const float FALLBACK_SAMPLE_RATE_HZ = 50000.0f;
static const double DDS_ACCUMULATOR_SCALE = 4294967296.0;

// FIR coefficients are normalized to roughly unity gain so filtering does not change the requested output amplitude.
const float FIR_COEFFS_GENTLE[8] = {0.0, 0.0, 0.1, 0.4, 0.4, 0.1, 0.0, 0.0};
const float FIR_COEFFS_MEDIUM[8] = {0.05, 0.05, 0.1, 0.3, 0.3, 0.1, 0.05, 0.05};
const float FIR_COEFFS_AGGRESSIVE[8] = {0.1, 0.1, 0.1, 0.2, 0.2, 0.1, 0.1, 0.1};

WaveformGenerator::WaveformGenerator() {
    _enabled = false;
    _swapPending = false;
    critical_section_init(&_stateLock);
    _waveformInstance = this;
    
    // Initialize States
    _activeState = &_stateA;
    _pendingState = &_stateB;
    
    // Defaults for _stateA
    _stateA.frequency = 50.0;
    _stateA.amplitude = 0.0;
    _stateA.phaseInc = 0;
    _stateA.filterType = FILTER_NONE;
    _stateA.iirAlpha = 0.0;
    _stateA.firProfile = FIR_GENTLE;
    _stateA.activePhaseOutputs = DEFAULT_PHASE_MODE;
    _stateA.phaseSlewDegreesPerSecond = 180.0f;
    _stateA.gainSlewPercentPerSecond = 50.0f;
    for(int i=0; i<4; i++) {
        _stateA.phaseOffsets[i] = 0;
        _stateA.channelGain[i] = 1.0f;
        _appliedPhaseOffsets[i] = 0;
        _appliedChannelGain[i] = 1.0f;
        _clippingCount[i] = 0;
    }
    
    // Start pending and active states identical so the first swap is safe even before any settings have been applied.
    *_pendingState = *((WaveformState*)_activeState);
    
    _lutSize = LUT_MAX_SIZE;
    _sampleRateHz = FALLBACK_SAMPLE_RATE_HZ;
    
    // Initialize per-channel state
    for(int i=0; i<4; i++) {
        _phaseAcc[i] = 0; // Only _phaseAcc[0] is used as master, others are derived
        _iirPrev[i] = 0.0;
        _lastSamples[i] = 0;
        for(int j=0; j<8; j++) _firBuffer[i][j] = 0;
    }
    _firIndex = 0;
    _appliedTuningInitialized = false;
    // Number of top accumulator bits used as the LUT index.
    _lutShift = 32 - (int)log2(_lutSize);
    
    _dmaBufferIndex[0] = 0;
    _dmaBufferIndex[1] = 1;
    _renderBufferIndex = 2;
    _dmaBufferNeutral[0] = false;
    _dmaBufferNeutral[1] = false;
    _lastBufferFillMs = 0;
    _bufferFillCount = 0;
    _dmaIrqCount = 0;
    _dmaRearmCount = 0;
    _dmaDesyncCount = 0;
    _neutralBufferCount = 0;
    _completedDmaChannels = 0;
    _lastServicedDmaIrqCount = 0;
    _dmaStarted = false;
}

void WaveformGenerator::begin() {
    generateLUT();
    setupPWM();
    setupDMA();
    
    // Pre-fill both ping-pong buffers before DMA starts so PWM never reads uninitialized sample memory.
    _dmaBufferNeutral[0] = fillBuffer(0);
    _dmaBufferNeutral[1] = fillBuffer(1);

    // Arm DMA before starting both PWM counters in one write. Preserve other
    // slices, such as the TFT backlight configured by Core 0.
    dma_start_channel_mask((1u << _dmaChan0) | (1u << _dmaChan2));
    hw_set_bits(&pwm_hw->en, (1u << _pwmSlice0) | (1u << _pwmSlice1));
    __atomic_store_n(&_dmaStarted, true, __ATOMIC_RELEASE);
}

void WaveformGenerator::setupPWM() {
    /*
     * RP2040 GPIO to PWM Slice Mapping:
     * GPIO 0 -> Slice 0 A
     * GPIO 1 -> Slice 0 B
     * GPIO 2 -> Slice 1 A
     * GPIO 3 -> Slice 1 B
     */
    
    gpio_set_function(PIN_PWM_PHASE_A, GPIO_FUNC_PWM);
    gpio_set_function(PIN_PWM_PHASE_B, GPIO_FUNC_PWM);
    gpio_set_function(PIN_PWM_PHASE_C, GPIO_FUNC_PWM);
#if ENABLE_4_CHANNEL_SUPPORT
    gpio_set_function(PIN_PWM_PHASE_D, GPIO_FUNC_PWM);
#endif
    
    _pwmSlice0 = pwm_gpio_to_slice_num(PIN_PWM_PHASE_A);
    _pwmSlice1 = pwm_gpio_to_slice_num(PIN_PWM_PHASE_C);
    
    pwm_config config = pwm_get_default_config();
    
    /*
     * Derive the carrier divider from the live system clock. The DDS phase
     * increment uses the resulting sample rate, keeping RP2040 and RP2350
     * builds on the configured carrier and motor frequency at any supported
     * system-clock selection.
     */
    float clockDivider = (float)clock_get_hz(clk_sys) /
        (PWM_CARRIER_FREQUENCY_HZ * ((float)PWM_WRAP_VALUE + 1.0f));
    if (!isfinite(clockDivider) || clockDivider < 1.0f) clockDivider = 1.0f;
    if (clockDivider > 255.0f) clockDivider = 255.0f;
    pwm_config_set_wrap(&config, PWM_WRAP_VALUE);
    pwm_config_set_clkdiv(&config, clockDivider);
    // Use the quantised 8.4 divider programmed into the hardware.
    float actualDivider = (float)config.div / 16.0f;
    lockState();
    _sampleRateHz = ((float)clock_get_hz(clk_sys) / actualDivider) / ((float)PWM_WRAP_VALUE + 1.0f);
    _activeState->phaseInc = frequencyToPhaseIncrement(_activeState->frequency);
    _pendingState->phaseInc = frequencyToPhaseIncrement(_pendingState->frequency);
    unlockState();
    
    // Configure both carrier slices while stopped, then align their counters before enabling them in one register write.
    pwm_init(_pwmSlice0, &config, false);
    pwm_init(_pwmSlice1, &config, false);
    pwm_set_counter(_pwmSlice0, 0);
    pwm_set_counter(_pwmSlice1, 0);
}

void WaveformGenerator::setupDMA() {
    // Claim four channels: ping/pong for slice 0 and ping/pong for slice 1.
    _dmaChan0 = dma_claim_unused_channel(true);
    _dmaChan1 = dma_claim_unused_channel(true);
    _dmaChan2 = dma_claim_unused_channel(true);
    _dmaChan3 = dma_claim_unused_channel(true);
    
    // --- Slice 0 (Phase A & B) ---
    dma_channel_config c0 = dma_channel_get_default_config(_dmaChan0);
    channel_config_set_transfer_data_size(&c0, DMA_SIZE_32);
    channel_config_set_read_increment(&c0, true);
    channel_config_set_ring(&c0, false, DMA_BUFFER_ADDRESS_BITS);
    channel_config_set_write_increment(&c0, false);
    channel_config_set_dreq(&c0, DREQ_PWM_WRAP0 + _pwmSlice0); // Pace by PWM wrap
    channel_config_set_chain_to(&c0, _dmaChan1); // Chain to Chan 1
    
    dma_channel_configure(
        _dmaChan0, &c0,
        &pwm_hw->slice[_pwmSlice0].cc, // Write to PWM CC register
        _dmaBufferSlice0[0],           // Read from Buffer 0
        DMA_BUFFER_SIZE,               // Transfer count
        false                          // Don't start yet
    );
    
    dma_channel_config c1 = dma_channel_get_default_config(_dmaChan1);
    channel_config_set_transfer_data_size(&c1, DMA_SIZE_32);
    channel_config_set_read_increment(&c1, true);
    channel_config_set_ring(&c1, false, DMA_BUFFER_ADDRESS_BITS);
    channel_config_set_write_increment(&c1, false);
    channel_config_set_dreq(&c1, DREQ_PWM_WRAP0 + _pwmSlice0);
    channel_config_set_chain_to(&c1, _dmaChan0); // Chain back to Chan 0
    
    dma_channel_configure(
        _dmaChan1, &c1,
        &pwm_hw->slice[_pwmSlice0].cc,
        _dmaBufferSlice0[1],           // Read from Buffer 1
        DMA_BUFFER_SIZE,
        false
    );
    
    // --- Slice 1 (Phase C & D) ---
    dma_channel_config c2 = dma_channel_get_default_config(_dmaChan2);
    channel_config_set_transfer_data_size(&c2, DMA_SIZE_32);
    channel_config_set_read_increment(&c2, true);
    channel_config_set_ring(&c2, false, DMA_BUFFER_ADDRESS_BITS);
    channel_config_set_write_increment(&c2, false);
    channel_config_set_dreq(&c2, DREQ_PWM_WRAP0 + _pwmSlice1);
    channel_config_set_chain_to(&c2, _dmaChan3);
    
    dma_channel_configure(
        _dmaChan2, &c2,
        &pwm_hw->slice[_pwmSlice1].cc,
        _dmaBufferSlice1[0],
        DMA_BUFFER_SIZE,
        false
    );
    
    dma_channel_config c3 = dma_channel_get_default_config(_dmaChan3);
    channel_config_set_transfer_data_size(&c3, DMA_SIZE_32);
    channel_config_set_read_increment(&c3, true);
    channel_config_set_ring(&c3, false, DMA_BUFFER_ADDRESS_BITS);
    channel_config_set_write_increment(&c3, false);
    channel_config_set_dreq(&c3, DREQ_PWM_WRAP0 + _pwmSlice1);
    channel_config_set_chain_to(&c3, _dmaChan2);
    
    dma_channel_configure(
        _dmaChan3, &c3,
        &pwm_hw->slice[_pwmSlice1].cc,
        _dmaBufferSlice1[1],
        DMA_BUFFER_SIZE,
        false
    );
    
    // Dedicated DMA IRQ line keeps waveform interrupts on Core 1 and avoids
    // sharing DMA_IRQ_0 with Core 0's SPI/I2C libraries.
    dma_channel_set_irq1_enabled(_dmaChan0, true);
    dma_channel_set_irq1_enabled(_dmaChan1, true);
    dma_channel_set_irq1_enabled(_dmaChan2, true);
    dma_channel_set_irq1_enabled(_dmaChan3, true);

    irq_add_shared_handler(DMA_IRQ_1, WaveformGenerator::dmaInterruptHandler, PICO_SHARED_IRQ_HANDLER_DEFAULT_ORDER_PRIORITY);
    irq_set_enabled(DMA_IRQ_1, true);
}

void __not_in_flash_func(WaveformGenerator::dmaInterruptHandler)() {
    WaveformGenerator& generator = *_waveformInstance;
    uint32_t pingMask = (1u << generator._dmaChan0) | (1u << generator._dmaChan2);
    uint32_t pongMask = (1u << generator._dmaChan1) | (1u << generator._dmaChan3);
    uint32_t completed = dma_hw->ints1 & (pingMask | pongMask);
    dma_hw->ints1 = completed;
    generator._completedDmaChannels |= completed;

    // Count a boundary only after both slices have completed the same buffer.
    // If flash programming masked interrupts, both slots may have finished.
    bool pingDone = (generator._completedDmaChannels & pingMask) == pingMask;
    bool pongDone = (generator._completedDmaChannels & pongMask) == pongMask;
    generator._completedDmaChannels &= ~((pingDone ? pingMask : 0u) | (pongDone ? pongMask : 0u));
    uint32_t boundaries = (uint32_t)pingDone + (uint32_t)pongDone;
    generator._dmaIrqCount += boundaries;
    if (generator._dmaBufferNeutral[0] && generator._dmaBufferNeutral[1]) {
        // Saturate so indefinitely idle output remains qualified across rollover.
        uint32_t neutral = generator._neutralBufferCount;
        if (neutral < POWER_STAGE_NEUTRAL_BUFFER_COUNT) {
            __atomic_store_n(&generator._neutralBufferCount, neutral + boundaries, __ATOMIC_RELEASE);
        }
    }
}

bool __not_in_flash_func(WaveformGenerator::canPublishBuffer)(int activeChannel0, int activeChannel1) const {
    // Leave at least four carrier wraps before either channel can chain.
    // Publication is two peripheral writes with Core 1 interrupts masked.
    return dma_channel_is_busy(activeChannel0) && dma_channel_is_busy(activeChannel1) &&
           dma_hw->ch[activeChannel0].transfer_count > 4 &&
           dma_hw->ch[activeChannel1].transfer_count > 4;
}

void __not_in_flash_func(WaveformGenerator::update)() {
    uint32_t irqCount = _dmaIrqCount;
    if (irqCount == _lastServicedDmaIrqCount) return;

    int slot;
    int activeChannel0;
    int activeChannel1;
    int freeChannel0;
    int freeChannel1;
    if (canPublishBuffer(_dmaChan0, _dmaChan2)) {
        slot = 1;
        activeChannel0 = _dmaChan0;
        activeChannel1 = _dmaChan2;
        freeChannel0 = _dmaChan1;
        freeChannel1 = _dmaChan3;
    } else if (canPublishBuffer(_dmaChan1, _dmaChan3)) {
        slot = 0;
        activeChannel0 = _dmaChan1;
        activeChannel1 = _dmaChan3;
        freeChannel0 = _dmaChan0;
        freeChannel1 = _dmaChan2;
    } else {
        return;
    }
    _lastServicedDmaIrqCount = irqCount;
    uint32_t startUs = time_us_32();
    bool neutral = fillBuffer(_renderBufferIndex);

    uint32_t irqState = save_and_disable_interrupts();
    // A lockout or late fill may have crossed a boundary. Leave the old
    // complete frame in place rather than writing either active DMA channel.
    if (irqCount == _dmaIrqCount && canPublishBuffer(activeChannel0, activeChannel1)) {
        dma_channel_set_read_addr(freeChannel0, _dmaBufferSlice0[_renderBufferIndex], false);
        dma_channel_set_read_addr(freeChannel1, _dmaBufferSlice1[_renderBufferIndex], false);
        _dmaBufferNeutral[slot] = neutral;
        if (!neutral) __atomic_store_n(&_neutralBufferCount, 0, __ATOMIC_RELEASE);

        uint8_t previousBuffer = _dmaBufferIndex[slot];
        _dmaBufferIndex[slot] = _renderBufferIndex;
        _renderBufferIndex = previousBuffer;
        _dmaRearmCount += 2;
        _bufferFillCount++;
        _lastBufferFillMs = millis();
    } else {
        _dmaDesyncCount++;
    }
    restore_interrupts(irqState);
    systemMonitor.recordCore1WorkMicros(time_us_32() - startUs);
}

bool __not_in_flash_func(WaveformGenerator::fillBuffer)(int bufferIndex) {
    if (!enabledAtomic()) {
        // Bridge inputs idle at neutral common-mode duty; linear builds retain
        // zero-duty idle. Discard filter memory so the next start is clean.
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_3PWM_BRIDGE
        const uint32_t disabledSliceWord = (512u << 16) | 512u;
#else
        const uint32_t disabledSliceWord = 0;
#endif
        for (int channel = 0; channel < 4; channel++) {
            _lastSamples[channel] = 0;
            _iirPrev[channel] = 0.0f;
            for (float& tap : _firBuffer[channel]) tap = 0.0f;
        }
        _appliedTuningInitialized = false;
        for (int i = 0; i < DMA_BUFFER_SIZE; i++) {
            _dmaBufferSlice0[bufferIndex][i] = disabledSliceWord;
            _dmaBufferSlice1[bufferIndex][i] = disabledSliceWord;
        }
        return true;
    }

    // Apply a pending Core 0 settings update between buffers so every sample in the buffer uses one coherent state.
    if (swapPendingAtomic()) {
        lockState();
        if (swapPendingAtomic()) {
            WaveformState* temp = (WaveformState*)_activeState;
            _activeState = _pendingState;
            _pendingState = temp;
            *_pendingState = *((WaveformState*)_activeState);
            storeSwapPending(false);
        }
        unlockState();
    }
    
    const volatile WaveformState* state = _activeState;
    updateAppliedTuning(state);
    
    for (int i = 0; i < DMA_BUFFER_SIZE; i++) {
        // Calculate samples for enabled phases; unused channels stay at the neutral sample before the 512 PWM offset is applied.
        int16_t samples[4];
        for (int ch = 0; ch < 4; ch++) {
            samples[ch] = (ch < state->activePhaseOutputs) ? generateSample(ch) : 0;
            _lastSamples[ch] = samples[ch];
        }
        
        // Advance the master phase once per sample. Per-channel phase offsets are added inside generateSample().
        _phaseAcc[0] += state->phaseInc;
        
        /*
         * Pack into 32-bit words for DMA
         * Slice 0: Phase A (GPIO 0) -> Channel A (Low 16), Phase B (GPIO 1) -> Channel B (High 16)
         * Slice 1: Phase C (GPIO 2) -> Channel A (Low 16), Phase D (GPIO 3) -> Channel B (High 16)
         */
        
        // Offset to 0-1023 range (Center 512)
        int32_t valA = 512 + samples[0];
        int32_t valB = 512 + samples[1];
        int32_t valC = 512 + samples[2];
        int32_t valD = 512 + samples[3];

        if (valA < 0 || valA > 1023) _clippingCount[0]++;
        if (valB < 0 || valB > 1023) _clippingCount[1]++;
        if (valC < 0 || valC > 1023) _clippingCount[2]++;
        if (valD < 0 || valD > 1023) _clippingCount[3]++;
        
        // Clamp to the 10-bit PWM range after offsetting the signed samples.
        if (valA < 0) valA = 0; else if (valA > 1023) valA = 1023;
        if (valB < 0) valB = 0; else if (valB > 1023) valB = 1023;
        if (valC < 0) valC = 0; else if (valC > 1023) valC = 1023;
        if (valD < 0) valD = 0; else if (valD > 1023) valD = 1023;
        
        _dmaBufferSlice0[bufferIndex][i] = ((uint32_t)valB << 16) | (uint32_t)valA;
        _dmaBufferSlice1[bufferIndex][i] = ((uint32_t)valD << 16) | (uint32_t)valC;
    }
    return false;
}

void WaveformGenerator::generateLUT() {
    // Full-scale LUT entries are +/-511 so adding the 512 PWM midpoint produces legal 10-bit duty values after clamping.
    for (int i = 0; i < _lutSize; i++) {
        float angle = (2.0 * PI * i) / _lutSize;
        _lut[i] = (int16_t)(sin(angle) * 511.0);
    }
}

void WaveformGenerator::lockState() {
    critical_section_enter_blocking(&_stateLock);
}

void WaveformGenerator::unlockState() {
    critical_section_exit(&_stateLock);
}

void WaveformGenerator::configure(const SpeedSettings& s) {
    // Configure phase and filtering without changing the current frequency.
    lockState();
    _pendingState->filterType = (FilterType)s.filterType;
    _pendingState->iirAlpha = isfinite(s.iirAlpha) ? s.iirAlpha : 0.5f;
    _pendingState->firProfile = (FirProfile)s.firProfile;
    
    for(int i=0; i<4; i++) {
        _pendingState->phaseOffsets[i] = phaseOffsetToAccumulator(s.phaseOffset[i]);
        _pendingState->channelGain[i] = (float)s.channelAmplitude[i] / 100.0f;
    }
    _pendingState->phaseSlewDegreesPerSecond = settings.get().phaseSlewDegreesPerSecond;
    _pendingState->gainSlewPercentPerSecond = settings.get().gainSlewPercentPerSecond;
    storeSwapPending(true);
    unlockState();
}

float WaveformGenerator::getFrequency() {
    lockState();
    float freq = _pendingState->frequency;
    unlockState();
    return freq;
}

void WaveformGenerator::setFrequency(float freq) {
    if (!isfinite(freq)) freq = 0.0f;
    if (freq > MAX_OUTPUT_FREQUENCY_HZ) freq = MAX_OUTPUT_FREQUENCY_HZ;
    if (freq < -MAX_OUTPUT_FREQUENCY_HZ) freq = -MAX_OUTPUT_FREQUENCY_HZ;
    lockState();
    _pendingState->frequency = freq;
    _pendingState->phaseInc = frequencyToPhaseIncrement(freq);
    storeSwapPending(true);
    unlockState();
}

void WaveformGenerator::setAmplitude(float amp) {
    // Public amplitude is normalized; MotorController applies settings limits before calling this function.
    if (!isfinite(amp)) amp = 0.0;
    if (amp < 0.0) amp = 0.0;
    if (amp > 1.0) amp = 1.0;
    lockState();
    _pendingState->amplitude = amp;
    storeSwapPending(true);
    unlockState();
}

void WaveformGenerator::updateSettings(float freq, const SpeedSettings& s, uint8_t phaseMode) {
    // Atomically publish a complete waveform tune: frequency, filters, and phase offsets. This is the preferred path during speed changes.
    if (!isfinite(freq)) freq = 0.0f;
    if (freq > MAX_OUTPUT_FREQUENCY_HZ) freq = MAX_OUTPUT_FREQUENCY_HZ;
    if (freq < -MAX_OUTPUT_FREQUENCY_HZ) freq = -MAX_OUTPUT_FREQUENCY_HZ;
    lockState();
    _pendingState->frequency = freq;
    _pendingState->phaseInc = frequencyToPhaseIncrement(freq);
    
    _pendingState->filterType = (FilterType)s.filterType;
    _pendingState->iirAlpha = isfinite(s.iirAlpha) ? s.iirAlpha : 0.5f;
    _pendingState->firProfile = (FirProfile)s.firProfile;
    if (phaseMode < PHASE_1 || phaseMode > MAX_ACTIVE_PHASE_OUTPUTS) phaseMode = DEFAULT_PHASE_MODE;
    _pendingState->activePhaseOutputs = phaseMode;
    
    for(int i=0; i<4; i++) {
        _pendingState->phaseOffsets[i] = phaseOffsetToAccumulator(s.phaseOffset[i]);
        _pendingState->channelGain[i] = (float)s.channelAmplitude[i] / 100.0f;
    }
    _pendingState->phaseSlewDegreesPerSecond = settings.get().phaseSlewDegreesPerSecond;
    _pendingState->gainSlewPercentPerSecond = settings.get().gainSlewPercentPerSecond;
    
    storeSwapPending(true);
    unlockState();
}

void WaveformGenerator::setEnabled(bool e) {
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM
    // Cut the motor pins even if Core 1 is stalled. The DMA rings and unrelated
    // PWM slices keep running so a later normal start can use fresh idle data.
    uint overrideLevel = e ? GPIO_OVERRIDE_NORMAL : GPIO_OVERRIDE_LOW;
    gpio_set_outover(PIN_PWM_PHASE_A, overrideLevel);
    gpio_set_outover(PIN_PWM_PHASE_B, overrideLevel);
    gpio_set_outover(PIN_PWM_PHASE_C, overrideLevel);
#if ENABLE_4_CHANNEL_SUPPORT
    gpio_set_outover(PIN_PWM_PHASE_D, overrideLevel);
#endif
#endif
    storeEnabled(e);
}

int16_t WaveformGenerator::getSample(int channel) {
    if (channel < 0 || channel >= 4) return 0;
    return _lastSamples[channel];
}

uint32_t WaveformGenerator::getLastBufferFillMs() const {
    return _lastBufferFillMs;
}

uint32_t WaveformGenerator::getBufferFillCount() const {
    return _bufferFillCount;
}

uint32_t WaveformGenerator::getDmaIrqCount() const {
    return _dmaIrqCount;
}

uint32_t WaveformGenerator::getNeutralBufferCount() const {
    return __atomic_load_n(&_neutralBufferCount, __ATOMIC_ACQUIRE);
}

uint32_t WaveformGenerator::getDmaRearmCount() const {
    return _dmaRearmCount;
}

uint32_t WaveformGenerator::getDmaDesyncCount() const {
    return _dmaDesyncCount;
}

float WaveformGenerator::getSampleRateHz() const {
    return __atomic_load_n(&_dmaStarted, __ATOMIC_ACQUIRE) ? _sampleRateHz : FALLBACK_SAMPLE_RATE_HZ;
}

bool WaveformGenerator::isDmaRunning() const {
    return __atomic_load_n(&_dmaStarted, __ATOMIC_ACQUIRE) &&
           (dma_channel_is_busy(_dmaChan0) || dma_channel_is_busy(_dmaChan1)) &&
           (dma_channel_is_busy(_dmaChan2) || dma_channel_is_busy(_dmaChan3));
}

uint32_t WaveformGenerator::getClippingCount(int channel) const {
    return channel >= 0 && channel < 4 ? _clippingCount[channel] : 0;
}

float WaveformGenerator::getModulationHeadroomPercent(int channel) {
    if (channel < 0 || channel >= 4) return 0.0f;
    lockState();
    float headroom = 100.0f - (_pendingState->amplitude * _pendingState->channelGain[channel] * 100.0f);
    unlockState();
    return headroom;
}

float WaveformGenerator::getAppliedPhaseDegrees(int channel) const {
    if (channel < 0 || channel >= 4) return 0.0f;
    return ((double)_appliedPhaseOffsets[channel] * 360.0) / DDS_ACCUMULATOR_SCALE;
}

float WaveformGenerator::getAppliedChannelGainPercent(int channel) const {
    return channel >= 0 && channel < 4 ? _appliedChannelGain[channel] * 100.0f : 0.0f;
}

void WaveformGenerator::updateAppliedTuning(const volatile WaveformState* state) {
    if (!_appliedTuningInitialized || state->phaseSlewDegreesPerSecond <= 0.0f) {
        for (int channel = 0; channel < 4; channel++) _appliedPhaseOffsets[channel] = state->phaseOffsets[channel];
    } else {
        double maxStepD = state->phaseSlewDegreesPerSecond * ((double)DMA_BUFFER_SIZE / _sampleRateHz) *
            (DDS_ACCUMULATOR_SCALE / 360.0);
        int32_t maxStep = (int32_t)fmax(1.0, fmin(maxStepD, 2147483647.0));
        for (int channel = 0; channel < 4; channel++) {
            int32_t delta = (int32_t)(state->phaseOffsets[channel] - _appliedPhaseOffsets[channel]);
            if (delta > maxStep) delta = maxStep;
            if (delta < -maxStep) delta = -maxStep;
            _appliedPhaseOffsets[channel] += delta;
        }
    }

    if (!_appliedTuningInitialized || state->gainSlewPercentPerSecond <= 0.0f) {
        for (int channel = 0; channel < 4; channel++) _appliedChannelGain[channel] = state->channelGain[channel];
    } else {
        float maxGainStep = (state->gainSlewPercentPerSecond / 100.0f) * ((float)DMA_BUFFER_SIZE / _sampleRateHz);
        for (int channel = 0; channel < 4; channel++) {
            float delta = state->channelGain[channel] - _appliedChannelGain[channel];
            if (delta > maxGainStep) delta = maxGainStep;
            if (delta < -maxGainStep) delta = -maxGainStep;
            _appliedChannelGain[channel] += delta;
        }
    }
    _appliedTuningInitialized = true;
}

uint32_t WaveformGenerator::frequencyToPhaseIncrement(float freq) const {
    if (!isfinite(freq)) freq = 0.0f;
    float sampleRate = _sampleRateHz;
    if (!isfinite(sampleRate) || sampleRate <= 0.0f) sampleRate = FALLBACK_SAMPLE_RATE_HZ;

    double incD = (double)freq * (DDS_ACCUMULATOR_SCALE / (double)sampleRate);
    if (!isfinite(incD)) return 0;

    int64_t inc = llround(incD);
    return (uint32_t)inc;
}

uint32_t WaveformGenerator::phaseOffsetToAccumulator(float degrees) const {
    if (!isfinite(degrees)) degrees = 0.0f;
    double normalized = fmod((double)degrees, 360.0);
    if (normalized < 0.0) normalized += 360.0;
    double scaled = floor((normalized / 360.0) * DDS_ACCUMULATOR_SCALE);
    if (scaled < 0.0 || scaled >= DDS_ACCUMULATOR_SCALE) return 0;
    return (uint32_t)scaled;
}

bool WaveformGenerator::enabledAtomic() const {
    return __atomic_load_n(&_enabled, __ATOMIC_ACQUIRE);
}

bool WaveformGenerator::swapPendingAtomic() const {
    return __atomic_load_n(&_swapPending, __ATOMIC_ACQUIRE);
}

void WaveformGenerator::storeEnabled(bool enabled) {
    __atomic_store_n(&_enabled, enabled, __ATOMIC_RELEASE);
}

void WaveformGenerator::storeSwapPending(bool pending) {
    __atomic_store_n(&_swapPending, pending, __ATOMIC_RELEASE);
}

int16_t __not_in_flash_func(WaveformGenerator::generateSample)(int channel) {
    const volatile WaveformState* state = _activeState;
    
    // Use the upper accumulator bits for the LUT index and the next ten bits for linear interpolation between adjacent LUT samples.
    uint32_t phase = _phaseAcc[0] + _appliedPhaseOffsets[channel];
    uint16_t index = phase >> _lutShift;
    uint16_t frac = (phase >> (_lutShift - 10)) & 0x3FF; 
    
    uint16_t nextIndex = (index + 1);
    if (nextIndex >= _lutSize) nextIndex = 0;
    
    int16_t s1 = _lut[index];
    int16_t s2 = _lut[nextIndex];
    
    int32_t val = s1 + (((s2 - s1) * (int32_t)frac) >> 10);
    val = (int32_t)(val * state->amplitude * _appliedChannelGain[channel]);
    
    if (state->filterType == FILTER_IIR) {
        // Lightweight one-pole smoothing for users who need gentler edges.
        float alpha = state->iirAlpha;
        float out = alpha * val + (1.0 - alpha) * _iirPrev[channel];
        _iirPrev[channel] = out;
        val = (int16_t)out;
    }
    else if (state->filterType == FILTER_FIR) {
        // The FIR history is per channel so phase outputs do not bleed together.
        for (int i = 7; i > 0; i--) {
            _firBuffer[channel][i] = _firBuffer[channel][i-1];
        }
        _firBuffer[channel][0] = val;
        
        float sum = 0;
        const float* coeffs;
        if (state->firProfile == FIR_GENTLE) coeffs = FIR_COEFFS_GENTLE;
        else if (state->firProfile == FIR_MEDIUM) coeffs = FIR_COEFFS_MEDIUM;
        else coeffs = FIR_COEFFS_AGGRESSIVE;
        
        for (int i = 0; i < 8; i++) {
            sum += _firBuffer[channel][i] * coeffs[i];
        }
        val = (int16_t)sum;
    }
    
    return (int16_t)val;
}
