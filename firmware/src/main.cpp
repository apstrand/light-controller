/**
 * RP2040-Zero 3-Channel High-Side PWM Light Controller Firmware
 *
 * Hardware:
 *   - Waveshare RP2040-Zero powered from 12V via L7805 + SS14
 *   - 3x High-Side PWM outputs (GP26/27/28) -> MMBT4401 NPN -> AOD21357 P-MOSFET
 *   - 3x EC11E rotary encoders w/ push-button + 3x external on/off switches (GP0..GP11)
 *
 * Behavior:
 *   - Power-up: all 3 circuits start OFF; last saved brightness levels loaded from flash.
 *   - Encoder push-button: toggles its light circuit ON/OFF on press.
 *   - External on/off switch: toggles its light circuit ON/OFF on any position change.
 *   - Encoder rotation: adjusts brightness from LOW to MAX while ON; ignored while OFF.
 *   - Flash persistence: saves updated brightness levels 5 s after the last adjustment.
 */

#include <Arduino.h>
#include <EEPROM.h>
#include <hardware/clocks.h>
#include <hardware/gpio.h>
#include <hardware/pwm.h>

#include "config.h"
#include "light_ctrl.h"

namespace {

light_ctrl::LightChannel       g_channels[light_cfg::kNumChannels];
light_ctrl::FlashSaveScheduler g_flash_sched;

void configurePwmChannel(uint8_t gpio_pin) {
    // Force pin LOW before handing off to PWM slice so lights never glitch at boot
    pinMode(gpio_pin, OUTPUT);
    digitalWrite(gpio_pin, LOW);

    gpio_set_function(gpio_pin, GPIO_FUNC_PWM);
    const uint slice = pwm_gpio_to_slice_num(gpio_pin);

    const uint32_t sys_clk_hz = clock_get_hz(clk_sys);
    const float clkdiv = static_cast<float>(sys_clk_hz) /
                         (static_cast<float>(light_cfg::kPwmFreqHz) *
                          static_cast<float>(light_cfg::kPwmWrap + 1U));

    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv(&cfg, clkdiv);
    pwm_config_set_wrap(&cfg, light_cfg::kPwmWrap);

    pwm_init(slice, &cfg, false);
    pwm_set_gpio_level(gpio_pin, 0);
    pwm_set_enabled(slice, true);
}

void writePwmDuty(uint8_t ch, uint16_t duty) {
    pwm_set_gpio_level(light_cfg::kChannelPins[ch].pwm, duty);
}

bool loadBrightnessFromFlash(uint8_t out_brightness[light_cfg::kNumChannels]) {
    light_ctrl::PersistedState raw{};
    EEPROM.get(0, raw);
    if (light_ctrl::decodePersistedState(
            raw,
            light_cfg::kFlashMagic,
            light_cfg::kFlashVersion,
            light_cfg::kMinBrightness,
            light_cfg::kMaxBrightness,
            out_brightness)) {
        return true;
    }

    for (uint8_t i = 0; i < light_cfg::kNumChannels; ++i) {
        out_brightness[i] = light_cfg::kDefaultBrightness;
    }
    return false;
}

void saveBrightnessToFlash(const uint8_t brightness[light_cfg::kNumChannels]) {
    const light_ctrl::PersistedState encoded = light_ctrl::encodePersistedState(
        light_cfg::kFlashMagic,
        light_cfg::kFlashVersion,
        brightness
    );
    EEPROM.put(0, encoded);
    EEPROM.commit();
}

} // namespace

void setup() {
    // 1. Immediately drive all 3 PWM outputs LOW before doing anything else
    for (uint8_t ch = 0; ch < light_cfg::kNumChannels; ++ch) {
        configurePwmChannel(light_cfg::kChannelPins[ch].pwm);
    }

    // 2. Non-blocking USB-CDC serial for optional bench diagnostics
    Serial.begin(115200);

    // 3. Configure all encoder and switch inputs (external 10k pull-ups on PCB;
    //    INPUT_PULLUP also allows standalone breadboard testing without external pull-ups)
    for (uint8_t ch = 0; ch < light_cfg::kNumChannels; ++ch) {
        const auto& p = light_cfg::kChannelPins[ch];
        pinMode(p.enc_a,  INPUT_PULLUP);
        pinMode(p.enc_b,  INPUT_PULLUP);
        pinMode(p.enc_sw, INPUT_PULLUP);
        pinMode(p.ext_sw, INPUT_PULLUP);
    }

    // Brief settle for RC input filters (tau <= 1.1 ms) before sampling initial switch states
    delay(5);

    // 4. Load saved brightness levels from flash (all channels still boot OFF)
    EEPROM.begin(light_cfg::kEepromSizeBytes);
    uint8_t initial_brightness[light_cfg::kNumChannels];
    const bool loaded = loadBrightnessFromFlash(initial_brightness);
    g_flash_sched.init(initial_brightness, light_cfg::kFlashSaveDelayMs);

    // 5. Initialize the 3 independent channel controllers with current physical switch states
    light_ctrl::ChannelConfig ctrl_cfg{};
    ctrl_cfg.min_level        = light_cfg::kMinBrightness;
    ctrl_cfg.max_level        = light_cfg::kMaxBrightness;
    ctrl_cfg.default_level    = light_cfg::kDefaultBrightness;
    ctrl_cfg.min_on_duty      = light_cfg::kPwmMinOnDuty;
    ctrl_cfg.max_duty         = light_cfg::kPwmMaxDuty;
    ctrl_cfg.gamma            = light_cfg::kGamma;
    ctrl_cfg.fade_time_ms     = light_cfg::kFadeTimeMs;
    ctrl_cfg.steps_per_detent = light_cfg::kStepsPerDetent;
    ctrl_cfg.invert_dir       = light_cfg::kInvertEncoderDir;
    ctrl_cfg.push_debounce_ms = light_cfg::kPushDebounceMs;
    ctrl_cfg.sw_debounce_ms   = light_cfg::kSwitchDebounceMs;

    const uint32_t now_ms = millis();
    for (uint8_t ch = 0; ch < light_cfg::kNumChannels; ++ch) {
        const auto& p = light_cfg::kChannelPins[ch];
        g_channels[ch].init(
            ctrl_cfg,
            initial_brightness[ch],
            digitalRead(p.enc_a)  != LOW,
            digitalRead(p.enc_b)  != LOW,
            digitalRead(p.enc_sw) != LOW,
            digitalRead(p.ext_sw) != LOW,
            now_ms
        );
        writePwmDuty(ch, 0);
    }

    if (Serial) {
        Serial.printf(
            "[light-ctrl] booted (%s flash) ch=[%u, %u, %u] all OFF\r\n",
            loaded ? "loaded" : "default",
            initial_brightness[0],
            initial_brightness[1],
            initial_brightness[2]
        );
    }
}

void loop() {
    const uint32_t now_ms = millis();
    bool any_brightness_changed = false;

    for (uint8_t ch = 0; ch < light_cfg::kNumChannels; ++ch) {
        const auto& p = light_cfg::kChannelPins[ch];
        const light_ctrl::ChannelEvents ev = g_channels[ch].update(
            digitalRead(p.enc_a)  != LOW,
            digitalRead(p.enc_b)  != LOW,
            digitalRead(p.enc_sw) != LOW,
            digitalRead(p.ext_sw) != LOW,
            now_ms
        );

        if (ev.pwm_changed) {
            writePwmDuty(ch, g_channels[ch].currentDuty());
        }

        if (ev.brightness_changed) {
            any_brightness_changed = true;
        }

        if ((ev.toggled || ev.brightness_changed) && Serial) {
            Serial.printf(
                "[CH%u] %s level=%u/%u target_pwm=%u\r\n",
                static_cast<unsigned>(ch + 1),
                g_channels[ch].isOn() ? "ON " : "OFF",
                static_cast<unsigned>(g_channels[ch].brightness()),
                static_cast<unsigned>(light_cfg::kMaxBrightness),
                static_cast<unsigned>(g_channels[ch].targetDuty())
            );
        }
    }

    if (any_brightness_changed) {
        g_flash_sched.notifyChange(now_ms);
    }

    // Debounced wear-leveled flash save after 5 s of idle brightness
    uint8_t current_levels[light_cfg::kNumChannels];
    for (uint8_t ch = 0; ch < light_cfg::kNumChannels; ++ch) {
        current_levels[ch] = g_channels[ch].brightness();
    }
    if (g_flash_sched.shouldSave(current_levels, now_ms)) {
        saveBrightnessToFlash(current_levels);
        g_flash_sched.markSaved(current_levels);
        if (Serial) {
            Serial.printf(
                "[flash] saved brightness=[%u, %u, %u]\r\n",
                current_levels[0],
                current_levels[1],
                current_levels[2]
            );
        }
    }
}
