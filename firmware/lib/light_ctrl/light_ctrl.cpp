#include "light_ctrl.h"

#include <math.h>
#include <string.h>

namespace light_ctrl {

// ---------------------------------------------------------------------------
// DebouncedInput
// ---------------------------------------------------------------------------
void DebouncedInput::init(bool initial_level, uint32_t debounce_ms, uint32_t now_ms) {
    stable_state_   = initial_level;
    last_raw_       = initial_level;
    last_change_ms_ = now_ms;
    debounce_ms_    = debounce_ms;
}

Edge DebouncedInput::update(bool raw_level, uint32_t now_ms) {
    if (raw_level != last_raw_) {
        last_raw_       = raw_level;
        last_change_ms_ = now_ms;
    }

    if (raw_level != stable_state_) {
        if ((uint32_t)(now_ms - last_change_ms_) >= debounce_ms_) {
            stable_state_ = raw_level;
            return stable_state_ ? Edge::Rising : Edge::Falling;
        }
    }
    return Edge::None;
}

// ---------------------------------------------------------------------------
// QuadratureDecoder
// ---------------------------------------------------------------------------
// Index = (prev_ab << 2) | curr_ab, where ab = (a << 1) | b
static constexpr int8_t kQuadTransitionTable[16] = {
     0, +1, -1,  0,
    -1,  0,  0, +1,
    +1,  0,  0, -1,
     0, -1, +1,  0,
};

void QuadratureDecoder::init(bool a, bool b, int8_t steps_per_detent, bool invert_dir) {
    prev_ab_          = static_cast<uint8_t>((a ? 2 : 0) | (b ? 1 : 0));
    accum_            = 0;
    steps_per_detent_ = (steps_per_detent > 0) ? steps_per_detent : 4;
    invert_dir_       = invert_dir;
}

int8_t QuadratureDecoder::update(bool a, bool b) {
    const uint8_t curr_ab = static_cast<uint8_t>((a ? 2 : 0) | (b ? 1 : 0));
    if (curr_ab == prev_ab_) {
        return 0;
    }

    const int8_t delta = kQuadTransitionTable[(prev_ab_ << 2) | curr_ab];
    prev_ab_ = curr_ab;

    if (delta == 0) {
        // Invalid 2-bit jump (missed pulse or noise) — ignore cleanly
        return 0;
    }

    accum_ = static_cast<int8_t>(accum_ + delta);

    int8_t detent = 0;
    if (accum_ >= steps_per_detent_) {
        accum_ = static_cast<int8_t>(accum_ - steps_per_detent_);
        detent = +1;
    } else if (accum_ <= -steps_per_detent_) {
        accum_ = static_cast<int8_t>(accum_ + steps_per_detent_);
        detent = -1;
    }

    return invert_dir_ ? static_cast<int8_t>(-detent) : detent;
}

// ---------------------------------------------------------------------------
// Gamma 2.2 Brightness Mapping
// ---------------------------------------------------------------------------
uint16_t brightnessToPwm(
    uint8_t  level,
    uint8_t  min_level,
    uint8_t  max_level,
    uint16_t min_on_duty,
    uint16_t max_duty,
    float    gamma
) {
    if (level <= min_level) {
        return min_on_duty;
    }
    if (level >= max_level) {
        return max_duty;
    }

    const float span = static_cast<float>(max_level - min_level);
    const float norm = static_cast<float>(level - min_level) / span;
    const float curved = powf(norm, gamma);
    const float duty_f = static_cast<float>(min_on_duty) +
                         curved * static_cast<float>(max_duty - min_on_duty);

    if (duty_f <= static_cast<float>(min_on_duty)) {
        return min_on_duty;
    }
    if (duty_f >= static_cast<float>(max_duty)) {
        return max_duty;
    }
    return static_cast<uint16_t>(duty_f + 0.5f);
}

// ---------------------------------------------------------------------------
// LightChannel
// ---------------------------------------------------------------------------
uint8_t LightChannel::clampBrightness(uint8_t lvl) const {
    if (lvl < cfg_.min_level) return cfg_.min_level;
    if (lvl > cfg_.max_level) return cfg_.max_level;
    return lvl;
}

void LightChannel::init(
    const ChannelConfig& cfg,
    uint8_t initial_brightness,
    bool enc_a,
    bool enc_b,
    bool enc_sw,
    bool ext_sw,
    uint32_t now_ms
) {
    cfg_             = cfg;
    is_on_           = false; // Always start OFF on power-up
    brightness_      = clampBrightness(initial_brightness);
    current_duty_    = 0;
    target_duty_     = 0;
    fade_start_duty_ = 0;
    fade_start_ms_   = now_ms;
    fading_          = false;

    encoder_.init(enc_a, enc_b, cfg_.steps_per_detent, cfg_.invert_dir);
    push_btn_.init(enc_sw, cfg_.push_debounce_ms, now_ms);
    ext_sw_.init(ext_sw, cfg_.sw_debounce_ms, now_ms);
}

void LightChannel::startFade(uint16_t new_target, uint32_t now_ms) {
    target_duty_ = new_target;
    if (cfg_.fade_time_ms == 0 || current_duty_ == target_duty_) {
        current_duty_ = target_duty_;
        fading_       = false;
        return;
    }
    fade_start_duty_ = current_duty_;
    fade_start_ms_   = now_ms;
    fading_          = true;
}

void LightChannel::stepFade(uint32_t now_ms) {
    if (!fading_) {
        return;
    }
    const uint32_t elapsed = (uint32_t)(now_ms - fade_start_ms_);
    if (elapsed >= cfg_.fade_time_ms) {
        current_duty_ = target_duty_;
        fading_       = false;
        return;
    }

    const int32_t diff = static_cast<int32_t>(target_duty_) - static_cast<int32_t>(fade_start_duty_);
    const int32_t interp = static_cast<int32_t>(fade_start_duty_) +
                           static_cast<int32_t>((static_cast<int64_t>(diff) * elapsed) / cfg_.fade_time_ms);
    current_duty_ = static_cast<uint16_t>(interp);
}

ChannelEvents LightChannel::update(
    bool enc_a,
    bool enc_b,
    bool enc_sw,
    bool ext_sw,
    uint32_t now_ms
) {
    ChannelEvents ev{};
    const uint16_t prev_duty = current_duty_;

    // 1. Always track quadrature transitions so knob stays in sync even while OFF
    const int8_t step = encoder_.update(enc_a, enc_b);

    // 2. Encoder push-button (active-LOW): toggle ON/OFF on falling edge (press)
    const Edge push_edge = push_btn_.update(enc_sw, now_ms);
    if (push_edge == Edge::Falling) {
        is_on_      = !is_on_;
        ev.toggled  = true;
    }

    // 3. External on/off switch (dry contact): toggle ON/OFF on ANY position change
    const Edge sw_edge = ext_sw_.update(ext_sw, now_ms);
    if (sw_edge == Edge::Falling || sw_edge == Edge::Rising) {
        is_on_      = !is_on_;
        ev.toggled  = true;
    }

    // 4. Rotation adjusts brightness ONLY while channel is ON (ignored while OFF)
    if (is_on_ && step != 0) {
        int16_t next = static_cast<int16_t>(brightness_) + static_cast<int16_t>(step);
        if (next < static_cast<int16_t>(cfg_.min_level)) next = cfg_.min_level;
        if (next > static_cast<int16_t>(cfg_.max_level)) next = cfg_.max_level;
        if (static_cast<uint8_t>(next) != brightness_) {
            brightness_           = static_cast<uint8_t>(next);
            ev.brightness_changed = true;
        }
    }

    // 5. Recompute target PWM whenever state or brightness changed
    if (ev.toggled || ev.brightness_changed) {
        const uint16_t new_target = is_on_
            ? brightnessToPwm(
                  brightness_,
                  cfg_.min_level,
                  cfg_.max_level,
                  cfg_.min_on_duty,
                  cfg_.max_duty,
                  cfg_.gamma
              )
            : 0;
        startFade(new_target, now_ms);
    }

    stepFade(now_ms);
    ev.pwm_changed = (current_duty_ != prev_duty);
    return ev;
}

// ---------------------------------------------------------------------------
// Flash Persistence Codec & Scheduler
// ---------------------------------------------------------------------------
uint8_t computeCrc8(const uint8_t* data, size_t len) {
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; ++bit) {
            if (crc & 0x80) {
                crc = static_cast<uint8_t>((crc << 1) ^ 0x07);
            } else {
                crc = static_cast<uint8_t>(crc << 1);
            }
        }
    }
    return crc;
}

PersistedState encodePersistedState(
    uint32_t magic,
    uint8_t  version,
    const uint8_t brightness[kChannelCount]
) {
    PersistedState s{};
    s.magic   = magic;
    s.version = version;
    memcpy(s.brightness, brightness, kChannelCount);
    s.crc8 = computeCrc8(reinterpret_cast<const uint8_t*>(&s), sizeof(PersistedState) - 1);
    return s;
}

bool decodePersistedState(
    const PersistedState& raw,
    uint32_t expected_magic,
    uint8_t  expected_version,
    uint8_t  min_level,
    uint8_t  max_level,
    uint8_t  out_brightness[kChannelCount]
) {
    if (raw.magic != expected_magic || raw.version != expected_version) {
        return false;
    }
    const uint8_t expected_crc = computeCrc8(
        reinterpret_cast<const uint8_t*>(&raw),
        sizeof(PersistedState) - 1
    );
    if (raw.crc8 != expected_crc) {
        return false;
    }

    for (uint8_t i = 0; i < kChannelCount; ++i) {
        uint8_t b = raw.brightness[i];
        if (b < min_level) b = min_level;
        if (b > max_level) b = max_level;
        out_brightness[i] = b;
    }
    return true;
}

void FlashSaveScheduler::init(const uint8_t initial_saved[kChannelCount], uint32_t delay_ms) {
    memcpy(last_saved_, initial_saved, kChannelCount);
    delay_ms_       = delay_ms;
    last_change_ms_ = 0;
    dirty_          = false;
}

void FlashSaveScheduler::notifyChange(uint32_t now_ms) {
    dirty_          = true;
    last_change_ms_ = now_ms;
}

bool FlashSaveScheduler::shouldSave(const uint8_t current[kChannelCount], uint32_t now_ms) const {
    if (!dirty_) {
        return false;
    }
    if ((uint32_t)(now_ms - last_change_ms_) < delay_ms_) {
        return false;
    }
    return memcmp(current, last_saved_, kChannelCount) != 0;
}

bool FlashSaveScheduler::hasPendingSave(const uint8_t current[kChannelCount]) const {
    return dirty_ && memcmp(current, last_saved_, kChannelCount) != 0;
}

void FlashSaveScheduler::markSaved(const uint8_t saved[kChannelCount]) {
    memcpy(last_saved_, saved, kChannelCount);
    dirty_ = false;
}

// ---------------------------------------------------------------------------
// Clock-Independent RP2040 PWM Timing & Duty Scaling
// ---------------------------------------------------------------------------
PwmTiming computePwmTiming(uint32_t sys_clk_hz, uint32_t target_freq_hz) {
    if (target_freq_hz == 0) {
        target_freq_hz = 1000;
    }

    // Ideal total ticks per PWM period = sys_clk_hz / target_freq_hz.
    // Maximum usable period with wrap <= 65534 (so wrap+1 = 65535 fits uint16_t) is 65535.
    const uint32_t max_period = 65535U;
    const uint32_t raw_ticks  = sys_clk_hz / target_freq_hz;

    if (raw_ticks <= max_period) {
        const uint16_t wrap = (raw_ticks > 1U) ? static_cast<uint16_t>(raw_ticks - 1U) : 1U;
        return {1.0f, wrap};
    }

    const uint16_t wrap = 65534U;
    float clkdiv = static_cast<float>(sys_clk_hz) /
                   (static_cast<float>(target_freq_hz) * static_cast<float>(wrap + 1U));
    if (clkdiv < 1.0f) {
        clkdiv = 1.0f;
    } else if (clkdiv > 255.9375f) {
        clkdiv = 255.9375f;
    }
    return {clkdiv, wrap};
}

uint16_t scaleDutyToWrap(uint16_t duty_u16, uint16_t wrap) {
    if (duty_u16 == 0) {
        return 0;
    }
    if (duty_u16 == 65535U) {
        return static_cast<uint16_t>(wrap + 1U); // True 100.0% continuous HIGH
    }
    const uint32_t scaled = (static_cast<uint32_t>(duty_u16) * static_cast<uint32_t>(wrap + 1U) + 32767U) / 65535U;
    return (scaled == 0) ? 1U : static_cast<uint16_t>(scaled);
}

// ---------------------------------------------------------------------------
// IdlePowerTracker
// ---------------------------------------------------------------------------
void IdlePowerTracker::init(uint32_t idle_delay_ms, uint32_t now_ms) {
    idle_delay_ms_    = idle_delay_ms;
    last_activity_ms_ = now_ms;
}

void IdlePowerTracker::notifyActivity(uint32_t now_ms) {
    last_activity_ms_ = now_ms;
}

bool IdlePowerTracker::shouldEnterDormant(
    bool all_channels_idle,
    bool all_inputs_ready,
    bool flash_dirty,
    bool usb_in_use,
    uint32_t now_ms
) const {
    if (!all_channels_idle || !all_inputs_ready || flash_dirty || usb_in_use) {
        return false;
    }
    return (uint32_t)(now_ms - last_activity_ms_) >= idle_delay_ms_;
}

} // namespace light_ctrl
