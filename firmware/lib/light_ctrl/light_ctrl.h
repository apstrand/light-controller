#pragma once

#include <stddef.h>
#include <stdint.h>

namespace light_ctrl {

enum class Edge : uint8_t {
    None = 0,
    Falling,
    Rising,
};

// ---------------------------------------------------------------------------
// Wrap-safe debounced digital input (uses unsigned subtraction on timestamps)
// ---------------------------------------------------------------------------
class DebouncedInput {
public:
    void init(bool initial_level, uint32_t debounce_ms, uint32_t now_ms = 0);
    Edge update(bool raw_level, uint32_t now_ms);
    bool state() const { return stable_state_; }
    bool isSettled() const { return stable_state_ == last_raw_; }

private:
    bool     stable_state_   = true;
    bool     last_raw_       = true;
    uint32_t last_change_ms_ = 0;
    uint32_t debounce_ms_    = 30;
};

// ---------------------------------------------------------------------------
// Gray-code state-machine quadrature decoder (rejects contact bounce)
// ---------------------------------------------------------------------------
class QuadratureDecoder {
public:
    void init(bool a, bool b, int8_t steps_per_detent = 4, bool invert_dir = false);

    // Returns -1, 0, or +1 detent steps. Must be called continuously even when
    // channel is OFF so internal state tracks the physical knob without drift.
    int8_t update(bool a, bool b);

private:
    uint8_t prev_ab_          = 0;
    int8_t  accum_            = 0;
    int8_t  steps_per_detent_ = 4;
    bool    invert_dir_       = false;
};

// ---------------------------------------------------------------------------
// Gamma 2.2 brightness-to-PWM mapping
// ---------------------------------------------------------------------------
uint16_t brightnessToPwm(
    uint8_t  level,
    uint8_t  min_level,
    uint8_t  max_level,
    uint16_t min_on_duty,
    uint16_t max_duty,
    float    gamma = 2.2f
);

// ---------------------------------------------------------------------------
// Single Light Circuit Controller
// ---------------------------------------------------------------------------
struct ChannelConfig {
    uint8_t  min_level        = 1;
    uint8_t  max_level        = 50;
    uint8_t  default_level    = 25;
    uint16_t min_on_duty      = 655;
    uint16_t max_duty         = 65535;
    float    gamma            = 2.2f;
    uint32_t fade_time_ms     = 80;
    int8_t   steps_per_detent = 4;
    bool     invert_dir       = false;
    uint32_t push_debounce_ms = 30;
    uint32_t sw_debounce_ms   = 50;
};

struct ChannelEvents {
    bool toggled            = false;
    bool brightness_changed = false;
    bool pwm_changed        = false;
};

class LightChannel {
public:
    void init(
        const ChannelConfig& cfg,
        uint8_t initial_brightness,
        bool enc_a,
        bool enc_b,
        bool enc_sw,
        bool ext_sw,
        uint32_t now_ms = 0
    );

    ChannelEvents update(
        bool enc_a,
        bool enc_b,
        bool enc_sw,
        bool ext_sw,
        uint32_t now_ms
    );

    bool     isOn() const { return is_on_; }
    bool     isIdle() const { return !is_on_ && current_duty_ == 0 && !fading_; }
    bool     isInputReadyForSleep() const {
        return push_btn_.isSettled() && ext_sw_.isSettled() && push_btn_.state();
    }
    bool     extSwitchState() const { return ext_sw_.state(); }
    uint8_t  brightness() const { return brightness_; }
    uint16_t targetDuty() const { return target_duty_; }
    uint16_t currentDuty() const { return current_duty_; }

private:
    void startFade(uint16_t new_target, uint32_t now_ms);
    void stepFade(uint32_t now_ms);
    uint8_t clampBrightness(uint8_t lvl) const;

    ChannelConfig     cfg_{};
    QuadratureDecoder encoder_{};
    DebouncedInput    push_btn_{};
    DebouncedInput    ext_sw_{};

    bool     is_on_           = false;
    uint8_t  brightness_      = 25;
    uint16_t current_duty_    = 0;
    uint16_t target_duty_     = 0;
    uint16_t fade_start_duty_ = 0;
    uint32_t fade_start_ms_   = 0;
    bool     fading_          = false;
};

// ---------------------------------------------------------------------------
// Flash Persistence Codec (CRC-8 verified) & Debounced Save Scheduler
// ---------------------------------------------------------------------------
static constexpr uint8_t kChannelCount = 3;

struct __attribute__((packed)) PersistedState {
    uint32_t magic;
    uint8_t  version;
    uint8_t  brightness[kChannelCount];
    uint8_t  crc8;
};

uint8_t computeCrc8(const uint8_t* data, size_t len);

PersistedState encodePersistedState(
    uint32_t magic,
    uint8_t  version,
    const uint8_t brightness[kChannelCount]
);

bool decodePersistedState(
    const PersistedState& raw,
    uint32_t expected_magic,
    uint8_t  expected_version,
    uint8_t  min_level,
    uint8_t  max_level,
    uint8_t  out_brightness[kChannelCount]
);

class FlashSaveScheduler {
public:
    void init(const uint8_t initial_saved[kChannelCount], uint32_t delay_ms);
    void notifyChange(uint32_t now_ms);
    bool shouldSave(const uint8_t current[kChannelCount], uint32_t now_ms) const;
    void markSaved(const uint8_t saved[kChannelCount]);
    bool isDirty() const { return dirty_; }
    bool hasPendingSave(const uint8_t current[kChannelCount]) const;

private:
    uint8_t  last_saved_[kChannelCount] = {0, 0, 0};
    uint32_t delay_ms_                  = 5000;
    uint32_t last_change_ms_            = 0;
    bool     dirty_                     = false;
};

// ---------------------------------------------------------------------------
// Clock-Independent RP2040 PWM Timing & Duty Scaling
// ---------------------------------------------------------------------------
struct PwmTiming {
    float    clkdiv; // Always >= 1.0f
    uint16_t wrap;   // PWM TOP register; setting level = wrap + 1 gives 100% DC HIGH
};

PwmTiming computePwmTiming(uint32_t sys_clk_hz, uint32_t target_freq_hz);
uint16_t  scaleDutyToWrap(uint16_t duty_u16, uint16_t wrap);

// ---------------------------------------------------------------------------
// Idle Power State Tracker (controls safe entry into RP2040 DORMANT mode)
// ---------------------------------------------------------------------------
class IdlePowerTracker {
public:
    void init(uint32_t idle_delay_ms, uint32_t now_ms = 0);
    void notifyActivity(uint32_t now_ms);
    bool shouldEnterDormant(
        bool all_channels_idle,
        bool all_inputs_ready,
        bool flash_dirty,
        bool usb_in_use,
        uint32_t now_ms
    ) const;

private:
    uint32_t idle_delay_ms_    = 5000;
    uint32_t last_activity_ms_ = 0;
};

} // namespace light_ctrl
