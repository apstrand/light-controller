/**
 * RP2040-Zero 3-Channel High-Side PWM Light Controller Firmware (Low-Power)
 *
 * Hardware:
 *   - Waveshare RP2040-Zero powered from 12V via L7805 + SS14
 *   - 3x High-Side PWM outputs (GP26/27/28) -> MMBT4401 NPN -> AOD21357 P-MOSFET
 *   - 3x EC11E rotary encoders w/ push-button + 3x external on/off switches (GP0..GP11)
 *
 * Power Management:
 *   - Runs at 60 MHz (obeys RP2040-E16 USB clock rule, avoids 1.15V core overvolt).
 *   - Stops unused ADC clock and disables PWM slices whenever all 3 lights are OFF.
 *   - Uses GPIO edge interrupts + Cortex-M0+ __wfi() sleep between events while active
 *     or while USB is connected (keeps /dev/ttyACM0 and 1200-baud flashing responsive).
 *   - Enters RP2040 XOSC DORMANT mode (~0.2-0.8 mA MCU draw) when running standalone
 *     on 12V with all 3 lights OFF and flash save complete; wakes asynchronously on
 *     any push-button press (GP2/6/10) or external switch position change (GP3/7/11).
 */

#include <Arduino.h>
#include <CoreClock.h>
#include <EEPROM.h>
#include <hardware/clocks.h>
#include <hardware/gpio.h>
#include <hardware/pll.h>
#include <hardware/pwm.h>
#include <hardware/structs/clocks.h>
#include <hardware/structs/rosc.h>
#include <hardware/structs/scb.h>
#include <hardware/sync.h>
#include <hardware/xosc.h>
#include <pico/runtime_init.h>
#include <tusb.h>

#include "config.h"
#include "light_ctrl.h"

namespace {

light_ctrl::LightChannel       g_channels[light_cfg::kNumChannels];
light_ctrl::FlashSaveScheduler g_flash_sched;
light_ctrl::IdlePowerTracker   g_idle_tracker;
light_ctrl::PwmTiming          g_pwm_timing{1.0f, 59999};
bool                           g_pwm_slices_active = false;
volatile bool                  g_gpio_activity     = false;

void onGpioEdgeIrq(uint /*gpio*/, uint32_t /*events*/) {
    g_gpio_activity = true;
}

bool isUsbInUse() {
    return tud_connected() && !tud_suspended();
}

void initPwmHardware() {
    g_pwm_timing = light_ctrl::computePwmTiming(clock_get_hz(clk_sys), light_cfg::kPwmFreqHz);

    // Park all 3 PWM outputs solidly LOW via SIO first (zero boot glitch)
    for (uint8_t ch = 0; ch < light_cfg::kNumChannels; ++ch) {
        const uint8_t pin = light_cfg::kChannelPins[ch].pwm;
        gpio_init(pin);
        gpio_set_dir(pin, GPIO_OUT);
        gpio_put(pin, 0);
    }

    // Configure slices (CH1/GP26 & CH2/GP27 share slice 5; CH3/GP28 is slice 6)
    // Leave disabled until a channel turns ON
    uint32_t configured_slices = 0;
    for (uint8_t ch = 0; ch < light_cfg::kNumChannels; ++ch) {
        const uint8_t pin   = light_cfg::kChannelPins[ch].pwm;
        const uint    slice = pwm_gpio_to_slice_num(pin);
        if ((configured_slices & (1U << slice)) == 0) {
            pwm_config cfg = pwm_get_default_config();
            pwm_config_set_clkdiv(&cfg, g_pwm_timing.clkdiv);
            pwm_config_set_wrap(&cfg, g_pwm_timing.wrap);
            pwm_init(slice, &cfg, false);
            configured_slices |= (1U << slice);
        }
        pwm_set_gpio_level(pin, 0);
    }
    g_pwm_slices_active = false;
}

void setPwmSlicesEnabled(bool enable) {
    if (enable == g_pwm_slices_active) {
        return;
    }

    if (enable) {
        // Re-sync timing in case clocks changed, zero levels, switch pins to PWM, enable
        g_pwm_timing = light_ctrl::computePwmTiming(clock_get_hz(clk_sys), light_cfg::kPwmFreqHz);
        uint32_t seen = 0;
        for (uint8_t ch = 0; ch < light_cfg::kNumChannels; ++ch) {
            const uint8_t pin   = light_cfg::kChannelPins[ch].pwm;
            const uint    slice = pwm_gpio_to_slice_num(pin);
            if ((seen & (1U << slice)) == 0) {
                pwm_set_clkdiv(slice, g_pwm_timing.clkdiv);
                pwm_set_wrap(slice, g_pwm_timing.wrap);
                seen |= (1U << slice);
            }
            pwm_set_gpio_level(pin, 0);
            gpio_set_function(pin, GPIO_FUNC_PWM);
        }
        for (uint s = 0; s < 8; ++s) {
            if (seen & (1U << s)) {
                pwm_set_enabled(s, true);
            }
        }
    } else {
        // Park pins solidly LOW in SIO before stopping slices (no frozen-HIGH risk)
        uint32_t seen = 0;
        for (uint8_t ch = 0; ch < light_cfg::kNumChannels; ++ch) {
            const uint8_t pin   = light_cfg::kChannelPins[ch].pwm;
            const uint    slice = pwm_gpio_to_slice_num(pin);
            pwm_set_gpio_level(pin, 0);
            gpio_put(pin, 0);
            gpio_set_function(pin, GPIO_FUNC_SIO);
            gpio_set_dir(pin, GPIO_OUT);
            seen |= (1U << slice);
        }
        for (uint s = 0; s < 8; ++s) {
            if (seen & (1U << s)) {
                pwm_set_enabled(s, false);
            }
        }
    }

    g_pwm_slices_active = enable;
}

void writePwmDuty(uint8_t ch, uint16_t duty_u16) {
    if (duty_u16 > 0 && !g_pwm_slices_active) {
        setPwmSlicesEnabled(true);
    }
    if (g_pwm_slices_active) {
        const uint16_t hw_level = light_ctrl::scaleDutyToWrap(duty_u16, g_pwm_timing.wrap);
        pwm_set_gpio_level(light_cfg::kChannelPins[ch].pwm, hw_level);
    }
}

void attachInputWakeIrqs() {
    // Register shared IO_BANK0 callback once, then enable edge IRQs on all 12 inputs
    constexpr uint32_t kBothEdges = GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL;
    bool callback_registered = false;
    for (uint8_t ch = 0; ch < light_cfg::kNumChannels; ++ch) {
        const auto& p = light_cfg::kChannelPins[ch];
        const uint8_t pins[4] = {p.enc_a, p.enc_b, p.enc_sw, p.ext_sw};
        for (uint8_t pin : pins) {
            if (!callback_registered) {
                gpio_set_irq_enabled_with_callback(pin, kBothEdges, true, &onGpioEdgeIrq);
                callback_registered = true;
            } else {
                gpio_set_irq_enabled(pin, kBothEdges, true);
            }
        }
    }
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

// Enter RP2040 XOSC DORMANT mode with asynchronous LEVEL wake on all 6 switch pins:
//   - Push-buttons (GP2, GP6, GP10): wake on LEVEL_LOW (pressed)
//   - External on/off switches (GP3, GP7, GP11): wake on opposite of resting state
void enterDormantUntilSwitchEvent() {
    setPwmSlicesEnabled(false);

    struct WakeSpec {
        uint8_t  pin;
        uint32_t event;
        bool     wake_level;
    };

    WakeSpec wakes[light_cfg::kNumChannels * 2];
    for (uint8_t ch = 0; ch < light_cfg::kNumChannels; ++ch) {
        const auto& p = light_cfg::kChannelPins[ch];
        // Push-button rests HIGH -> wake on LOW
        wakes[ch * 2] = {p.enc_sw, GPIO_IRQ_LEVEL_LOW, false};
        // External toggle switch -> wake when it flips away from its resting level
        const bool resting_high = g_channels[ch].extSwitchState();
        wakes[ch * 2 + 1] = {
            p.ext_sw,
            resting_high ? GPIO_IRQ_LEVEL_LOW : GPIO_IRQ_LEVEL_HIGH,
            !resting_high
        };
    }

    const uint32_t irq_state = save_and_disable_interrupts();

    // Abort cleanly if any switch already transitioned before entering dormant
    bool already_triggered = false;
    for (const auto& w : wakes) {
        if ((gpio_get(w.pin) != 0) == w.wake_level) {
            already_triggered = true;
            break;
        }
    }

    if (!already_triggered) {
        // Arm asynchronous level-triggered dormant wake on all 6 switch pins
        for (const auto& w : wakes) {
            gpio_set_dormant_irq_enabled(w.pin, w.event, true);
        }

        // Switch clocks off PLLs onto 12 MHz XOSC and stop PLLs + ROSC
        clock_configure_undivided(clk_ref, CLOCKS_CLK_REF_CTRL_SRC_VALUE_XOSC_CLKSRC, 0, XOSC_HZ);
        clock_configure_undivided(clk_sys, CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLK_REF, 0, XOSC_HZ);
        clock_stop(clk_adc);
        clock_stop(clk_usb);
        clock_configure(clk_peri, 0, CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLK_SYS, XOSC_HZ, XOSC_HZ);
        pll_deinit(pll_sys);
        pll_deinit(pll_usb);

        const uint32_t saved_rosc = rosc_hw->ctrl;
        rosc_hw->ctrl = (saved_rosc & ~ROSC_CTRL_ENABLE_BITS) |
                        (ROSC_CTRL_ENABLE_VALUE_DISABLE << ROSC_CTRL_ENABLE_LSB);
        while (rosc_hw->status & ROSC_STATUS_STABLE_BITS) {
        }

        const uint32_t saved_sleep_en0 = clocks_hw->sleep_en0;
        const uint32_t saved_sleep_en1 = clocks_hw->sleep_en1;
        clocks_hw->sleep_en0 = 0;
        clocks_hw->sleep_en1 = 0;

        scb_hw->scr |= M0PLUS_SCR_SLEEPDEEP_BITS;

        // Stops XOSC completely until one of the 6 switch pins hits its wake level
        xosc_dormant();

        // --- Woken up! Restore deep-sleep bit, clocks, and core F_CPU ---
        scb_hw->scr &= ~M0PLUS_SCR_SLEEPDEEP_BITS;
        clocks_hw->sleep_en0 = saved_sleep_en0;
        clocks_hw->sleep_en1 = saved_sleep_en1;

        for (const auto& w : wakes) {
            gpio_acknowledge_irq(w.pin, w.event);
            gpio_set_dormant_irq_enabled(w.pin, w.event, false);
        }

        rosc_hw->ctrl = saved_rosc;
        while (!(rosc_hw->status & ROSC_STATUS_STABLE_BITS)) {
        }

        runtime_init_clocks();
        __applyCoreClockConfig();
        clock_stop(clk_adc); // Keep unused ADC clock off
    }

    restore_interrupts(irq_state);

    // Stay awake for at least kDormantIdleDelayMs to debounce and process the wake input
    g_gpio_activity = true;
    g_idle_tracker.notifyActivity(millis());
}

} // namespace

void setup() {
    // 1. Immediately park all 3 PWM outputs LOW and configure PWM slices (kept OFF at boot)
    initPwmHardware();

    // 2. Stop unused ADC clock to save dynamic power
    clock_stop(clk_adc);

    // 3. Non-blocking USB-CDC serial for optional bench diagnostics
    Serial.begin(115200);

    // 4. Configure all encoder and switch inputs
    for (uint8_t ch = 0; ch < light_cfg::kNumChannels; ++ch) {
        const auto& p = light_cfg::kChannelPins[ch];
        pinMode(p.enc_a,  INPUT_PULLUP);
        pinMode(p.enc_b,  INPUT_PULLUP);
        pinMode(p.enc_sw, INPUT_PULLUP);
        pinMode(p.ext_sw, INPUT_PULLUP);
    }

    // Brief settle for RC input filters (tau <= 1.1 ms) before sampling initial switch states
    delay(5);

    // 5. Load saved brightness levels from flash (all channels still boot OFF)
    EEPROM.begin(light_cfg::kEepromSizeBytes);
    uint8_t initial_brightness[light_cfg::kNumChannels];
    const bool loaded = loadBrightnessFromFlash(initial_brightness);
    g_flash_sched.init(initial_brightness, light_cfg::kFlashSaveDelayMs);

    // 6. Initialize the 3 independent channel controllers with current physical switch states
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
    }

    // 7. Enable GPIO edge IRQs so __wfi() wakes instantly on any knob/button/switch change
    attachInputWakeIrqs();
    g_idle_tracker.init(light_cfg::kDormantIdleDelayMs, now_ms);

    if (Serial) {
        Serial.printf(
            "[light-ctrl] booted @ %lu MHz (%s flash) ch=[%u, %u, %u] all OFF\r\n",
            static_cast<unsigned long>(clock_get_hz(clk_sys) / 1000000UL),
            loaded ? "loaded" : "default",
            initial_brightness[0],
            initial_brightness[1],
            initial_brightness[2]
        );
    }
}

void loop() {
    g_gpio_activity = false;
    const uint32_t now_ms = millis();

    bool any_brightness_changed = false;
    bool all_channels_idle      = true;
    bool all_inputs_ready       = true;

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

        if (ev.toggled || ev.brightness_changed || ev.pwm_changed) {
            g_idle_tracker.notifyActivity(now_ms);
        }

        if (!g_channels[ch].isIdle()) {
            all_channels_idle = false;
        }
        if (!g_channels[ch].isInputReadyForSleep()) {
            all_inputs_ready = false;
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

    // Power-gate PWM slices whenever all 3 channels are completely OFF
    if (all_channels_idle && g_pwm_slices_active) {
        setPwmSlicesEnabled(false);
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

    // Standalone deep DORMANT sleep when all 3 lights are OFF, flash is clean, and no USB host
    if (light_cfg::kEnableDormantSleep &&
        g_idle_tracker.shouldEnterDormant(
            all_channels_idle,
            all_inputs_ready,
            g_flash_sched.hasPendingSave(current_levels),
            isUsbInUse(),
            now_ms)) {
        enterDormantUntilSwitchEvent();
        return;
    }

    // Light CPU sleep until next SysTick (1 ms), USB IRQ, or GPIO edge IRQ
    if (!g_gpio_activity) {
        __wfi();
    }
}
