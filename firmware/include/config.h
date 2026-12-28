#pragma once

#include <stdint.h>

namespace light_cfg {

// ---------------------------------------------------------------------------
// Hardware Pinout (Waveshare RP2040-Zero — matches light-controller.kicad_sch)
// ---------------------------------------------------------------------------
struct ChannelPins {
    uint8_t enc_a;   // Rotary encoder quadrature A (active-LOW w/ pull-up)
    uint8_t enc_b;   // Rotary encoder quadrature B (active-LOW w/ pull-up)
    uint8_t enc_sw;  // Rotary encoder push-button switch (active-LOW)
    uint8_t ext_sw;  // External on/off toggle/wall switch (dry contact to GND)
    uint8_t pwm;     // Active-HIGH PWM output -> MMBT4401 NPN -> AOD21357 P-MOSFET
};

static constexpr uint8_t kNumChannels = 3;

static constexpr ChannelPins kChannelPins[kNumChannels] = {
    // CH1: GP0, GP1, GP2, GP3  -> GP26 (PWM5A)
    {0, 1, 2, 3, 26},
    // CH2: GP4, GP5, GP6, GP7  -> GP27 (PWM5B)
    {4, 5, 6, 7, 27},
    // CH3: GP8, GP9, GP10, GP11 -> GP28 (PWM6A)
    {8, 9, 10, 11, 28},
};

// ---------------------------------------------------------------------------
// PWM Configuration (optimized for 1k pull-up NPN -> AOD21357 P-MOSFET)
// ---------------------------------------------------------------------------
static constexpr uint32_t kPwmFreqHz    = 1000;   // 1 kHz: flicker-free & low switching loss
static constexpr uint16_t kPwmMaxDuty   = 65535;  // Logical 16-bit full-on (scaled to HW wrap)
// Minimum ON duty (~1.0% -> 10 us pulse at 1 kHz, cleanly above ~5.5 us P-MOSFET turn-off)
static constexpr uint16_t kPwmMinOnDuty = 655;

// ---------------------------------------------------------------------------
// Low-Power Management
// ---------------------------------------------------------------------------
// Enter RP2040 XOSC DORMANT mode (~0.2-0.8 mA MCU draw) when all 3 circuits
// are OFF, flash save is done, no USB host is connected, and idle >= delay.
static constexpr bool     kEnableDormantSleep = true;
static constexpr uint32_t kDormantIdleDelayMs = 5000;  // Boot/post-wake grace before dormant

// ---------------------------------------------------------------------------
// Brightness & Dimming Behavior
// ---------------------------------------------------------------------------
static constexpr uint8_t kMinBrightness     = 1;     // Lowest visible dim level when ON
static constexpr uint8_t kMaxBrightness     = 50;    // Maximum brightness (~2 turns on 24-detent EC11)
static constexpr uint8_t kDefaultBrightness = 25;    // 50% default when flash is uninitialized
static constexpr float   kGamma             = 2.2f;  // Perceptually linear LED dimming curve
static constexpr uint32_t kFadeTimeMs       = 80;    // Smooth ramp duration on ON/OFF & steps (0 = instant)

// ---------------------------------------------------------------------------
// Encoder & Switch Conditioning
// ---------------------------------------------------------------------------
// Standard EC11 encoders produce 4 Gray-code transitions per physical detent.
// Set to 2 if using half-step / 2-transition-per-detent encoders.
static constexpr int8_t   kStepsPerDetent   = 4;
static constexpr bool     kInvertEncoderDir = true;  // Reversed to match physical CW = brighter

static constexpr uint32_t kPushDebounceMs   = 30;    // Encoder push-button debounce
static constexpr uint32_t kSwitchDebounceMs = 50;    // External on/off toggle/wall switch debounce

// ---------------------------------------------------------------------------
// Flash Persistence (wear-leveled debounced save)
// ---------------------------------------------------------------------------
static constexpr uint32_t kFlashSaveDelayMs = 5000;  // Save 5 s after last brightness edit
static constexpr uint32_t kFlashMagic       = 0x4C435452UL; // "LCTR"
static constexpr uint8_t  kFlashVersion     = 1;
static constexpr uint16_t kEepromSizeBytes  = 256;

} // namespace light_cfg
