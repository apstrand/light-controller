#include <unity.h>

#include "config.h"
#include "light_ctrl.h"

using namespace light_ctrl;

namespace {

ChannelConfig makeTestConfig(uint32_t fade_ms = 0) {
    ChannelConfig cfg{};
    cfg.min_level        = light_cfg::kMinBrightness;
    cfg.max_level        = light_cfg::kMaxBrightness;
    cfg.default_level    = light_cfg::kDefaultBrightness;
    cfg.min_on_duty      = light_cfg::kPwmMinOnDuty;
    cfg.max_duty         = light_cfg::kPwmMaxDuty;
    cfg.gamma            = light_cfg::kGamma;
    cfg.fade_time_ms     = fade_ms;
    cfg.steps_per_detent = 4;
    cfg.invert_dir       = false;
    cfg.push_debounce_ms = 30;
    cfg.sw_debounce_ms   = 50;
    return cfg;
}

// Simulate one full 4-state Gray-code CW detent starting & ending at (1, 1)
// CW cycle in table: 11 -> 10 -> 00 -> 01 -> 11 (+1 per transition = +4)
void rotateDetents(
    LightChannel& ch,
    int detents,
    bool enc_sw,
    bool ext_sw,
    uint32_t& now_ms
) {
    static constexpr bool kCwSeq[4][2] = {
        {true,  false}, // 10
        {false, false}, // 00
        {false, true},  // 01
        {true,  true},  // 11
    };
    static constexpr bool kCcwSeq[4][2] = {
        {false, true},  // 01
        {false, false}, // 00
        {true,  false}, // 10
        {true,  true},  // 11
    };

    const int count = detents >= 0 ? detents : -detents;
    const auto& seq = detents >= 0 ? kCwSeq : kCcwSeq;
    for (int d = 0; d < count; ++d) {
        for (int s = 0; s < 4; ++s) {
            now_ms += 1;
            ch.update(seq[s][0], seq[s][1], enc_sw, ext_sw, now_ms);
        }
    }
}

void pressPushButton(LightChannel& ch, bool ext_sw, uint32_t& now_ms) {
    now_ms += 1;
    ch.update(true, true, false, ext_sw, now_ms);
    now_ms += 35;
    ch.update(true, true, false, ext_sw, now_ms); // falling edge -> toggle
    now_ms += 10;
    ch.update(true, true, true, ext_sw, now_ms);
    now_ms += 35;
    ch.update(true, true, true, ext_sw, now_ms);  // rising edge -> no toggle
}

void flipExternalSwitch(LightChannel& ch, bool& ext_sw, uint32_t& now_ms) {
    ext_sw = !ext_sw;
    now_ms += 1;
    ch.update(true, true, true, ext_sw, now_ms);
    now_ms += 55;
    ch.update(true, true, true, ext_sw, now_ms);  // stable edge -> toggle
}

} // namespace

void test_boots_off_regardless_of_external_switch_position() {
    for (int init_sw = 0; init_sw <= 1; ++init_sw) {
        LightChannel ch;
        const bool sw = (init_sw != 0);
        ch.init(makeTestConfig(), 30, true, true, true, sw, 0);

        TEST_ASSERT_FALSE(ch.isOn());
        TEST_ASSERT_EQUAL_UINT8(30, ch.brightness());
        TEST_ASSERT_EQUAL_UINT16(0, ch.currentDuty());

        // Holding the initial switch state for 200 ms must NOT spuriously toggle
        for (uint32_t t = 10; t <= 200; t += 10) {
            auto ev = ch.update(true, true, true, sw, t);
            TEST_ASSERT_FALSE(ev.toggled);
            TEST_ASSERT_FALSE(ch.isOn());
        }
    }
}

void test_push_button_toggles_on_press_only_and_rejects_bounce() {
    LightChannel ch;
    ch.init(makeTestConfig(), 25, true, true, true, true, 0);

    // Short 15 ms glitch (< 30 ms debounce) must be ignored
    ch.update(true, true, false, true, 10);
    ch.update(true, true, false, true, 25);
    ch.update(true, true, true,  true, 26);
    ch.update(true, true, true,  true, 100);
    TEST_ASSERT_FALSE(ch.isOn());

    // Valid press toggles ON; release does NOT toggle OFF
    uint32_t t = 100;
    ch.update(true, true, false, true, t);
    t += 30;
    auto ev_press = ch.update(true, true, false, true, t);
    TEST_ASSERT_TRUE(ev_press.toggled);
    TEST_ASSERT_TRUE(ch.isOn());
    TEST_ASSERT_GREATER_THAN_UINT16(0, ch.currentDuty());

    t += 10;
    ch.update(true, true, true, true, t);
    t += 40;
    auto ev_release = ch.update(true, true, true, true, t);
    TEST_ASSERT_FALSE(ev_release.toggled);
    TEST_ASSERT_TRUE(ch.isOn());

    // Second press toggles OFF
    pressPushButton(ch, true, t);
    TEST_ASSERT_FALSE(ch.isOn());
    TEST_ASSERT_EQUAL_UINT16(0, ch.currentDuty());
}

void test_external_switch_toggles_on_both_edges_and_3way_with_pushbutton() {
    LightChannel ch;
    bool ext_sw = true;
    ch.init(makeTestConfig(), 25, true, true, true, ext_sw, 0);
    uint32_t t = 0;

    // Flip external switch HIGH -> LOW: turns ON
    flipExternalSwitch(ch, ext_sw, t);
    TEST_ASSERT_TRUE(ch.isOn());

    // Flip external switch LOW -> HIGH: turns OFF
    flipExternalSwitch(ch, ext_sw, t);
    TEST_ASSERT_FALSE(ch.isOn());

    // 3-way behavior: turn ON with push-button, turn OFF with external switch
    pressPushButton(ch, ext_sw, t);
    TEST_ASSERT_TRUE(ch.isOn());
    flipExternalSwitch(ch, ext_sw, t);
    TEST_ASSERT_FALSE(ch.isOn());

    // Turn ON with external switch, turn OFF with push-button
    flipExternalSwitch(ch, ext_sw, t);
    TEST_ASSERT_TRUE(ch.isOn());
    pressPushButton(ch, ext_sw, t);
    TEST_ASSERT_FALSE(ch.isOn());
}

void test_rotation_ignored_while_off_and_no_stale_jump_on_turn_on() {
    LightChannel ch;
    ch.init(makeTestConfig(), 20, true, true, true, true, 0);
    uint32_t t = 0;

    // Rotate 10 detents CW and 3 partial transitions while OFF
    rotateDetents(ch, +10, true, true, t);
    TEST_ASSERT_FALSE(ch.isOn());
    TEST_ASSERT_EQUAL_UINT8(20, ch.brightness());
    TEST_ASSERT_EQUAL_UINT16(0, ch.currentDuty());

    // Turn ON via push-button: brightness must still be 20
    pressPushButton(ch, true, t);
    TEST_ASSERT_TRUE(ch.isOn());
    TEST_ASSERT_EQUAL_UINT8(20, ch.brightness());

    // Now rotating CW increments brightness cleanly
    rotateDetents(ch, +5, true, true, t);
    TEST_ASSERT_EQUAL_UINT8(25, ch.brightness());
}

void test_rotation_clamps_from_low_to_max_with_monotonic_gamma_pwm() {
    LightChannel ch;
    ch.init(makeTestConfig(), 25, true, true, true, true, 0);
    uint32_t t = 0;
    pressPushButton(ch, true, t);

    // Spin way down past minimum -> clamps at kMinBrightness (1) with kPwmMinOnDuty
    rotateDetents(ch, -100, true, true, t);
    TEST_ASSERT_EQUAL_UINT8(light_cfg::kMinBrightness, ch.brightness());
    TEST_ASSERT_EQUAL_UINT16(light_cfg::kPwmMinOnDuty, ch.currentDuty());

    // Step all the way up to max and verify strict monotonic PWM increase
    uint16_t prev_pwm = ch.currentDuty();
    for (uint8_t lvl = light_cfg::kMinBrightness + 1; lvl <= light_cfg::kMaxBrightness; ++lvl) {
        rotateDetents(ch, +1, true, true, t);
        TEST_ASSERT_EQUAL_UINT8(lvl, ch.brightness());
        TEST_ASSERT_GREATER_THAN_UINT16(prev_pwm, ch.currentDuty());
        prev_pwm = ch.currentDuty();
    }
    TEST_ASSERT_EQUAL_UINT16(light_cfg::kPwmMaxDuty, ch.currentDuty());

    // Spin further CW -> stays clamped at max
    rotateDetents(ch, +20, true, true, t);
    TEST_ASSERT_EQUAL_UINT8(light_cfg::kMaxBrightness, ch.brightness());
    TEST_ASSERT_EQUAL_UINT16(light_cfg::kPwmMaxDuty, ch.currentDuty());
}

void test_smooth_fade_ramps_to_target() {
    LightChannel ch;
    ch.init(makeTestConfig(/*fade_ms=*/80), 50, true, true, true, true, 0);

    // Turn ON at t = 30
    ch.update(true, true, false, true, 0);
    ch.update(true, true, false, true, 30);
    TEST_ASSERT_TRUE(ch.isOn());
    TEST_ASSERT_EQUAL_UINT16(light_cfg::kPwmMaxDuty, ch.targetDuty());
    TEST_ASSERT_EQUAL_UINT16(0, ch.currentDuty());

    // Halfway through 80 ms fade (t = 70) -> ~50% of target duty
    ch.update(true, true, false, true, 70);
    TEST_ASSERT_UINT16_WITHIN(1000, light_cfg::kPwmMaxDuty / 2, ch.currentDuty());

    // At t = 110 -> reaches exact full target duty
    ch.update(true, true, false, true, 110);
    TEST_ASSERT_EQUAL_UINT16(light_cfg::kPwmMaxDuty, ch.currentDuty());
}

void test_flash_codec_crc_and_debounced_save_scheduler() {
    const uint8_t levels[3] = {10, 25, 50};
    auto encoded = encodePersistedState(light_cfg::kFlashMagic, light_cfg::kFlashVersion, levels);

    uint8_t decoded[3] = {0, 0, 0};
    TEST_ASSERT_TRUE(decodePersistedState(
        encoded,
        light_cfg::kFlashMagic,
        light_cfg::kFlashVersion,
        light_cfg::kMinBrightness,
        light_cfg::kMaxBrightness,
        decoded
    ));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(levels, decoded, 3);

    // Corrupt a single byte -> CRC check must fail
    auto corrupted = encoded;
    corrupted.brightness[1] ^= 0x01;
    TEST_ASSERT_FALSE(decodePersistedState(
        corrupted,
        light_cfg::kFlashMagic,
        light_cfg::kFlashVersion,
        light_cfg::kMinBrightness,
        light_cfg::kMaxBrightness,
        decoded
    ));

    // Debounced save scheduler: waits 5 s idle, skips write if value returned to saved
    FlashSaveScheduler sched;
    sched.init(levels, 5000);

    uint8_t cur[3] = {12, 25, 50};
    sched.notifyChange(1000);
    TEST_ASSERT_FALSE(sched.shouldSave(cur, 5999));
    TEST_ASSERT_TRUE(sched.shouldSave(cur, 6000));

    // If user returns brightness to original saved value before save, skip flash write and don't block dormant!
    TEST_ASSERT_FALSE(sched.shouldSave(levels, 6000));
    TEST_ASSERT_FALSE(sched.hasPendingSave(levels));
    TEST_ASSERT_TRUE(sched.hasPendingSave(cur));

    // After marking saved, no duplicate write
    sched.markSaved(cur);
    TEST_ASSERT_FALSE(sched.shouldSave(cur, 20000));
}

void test_encoder_invert_direction() {
    auto cfg = makeTestConfig();
    cfg.invert_dir = true;

    LightChannel ch;
    ch.init(cfg, 25, true, true, true, true, 0);
    uint32_t t = 0;
    pressPushButton(ch, true, t);

    // With invert_dir=true, +3 raw steps decrease brightness and -5 raw steps increase it
    rotateDetents(ch, +3, true, true, t);
    TEST_ASSERT_EQUAL_UINT8(22, ch.brightness());
    rotateDetents(ch, -5, true, true, t);
    TEST_ASSERT_EQUAL_UINT8(27, ch.brightness());
}

void test_pwm_timing_and_duty_scaling() {
    // At 60 MHz, 1 kHz PWM -> clkdiv = 1.0, wrap = 59999 (exact 1000.00 Hz)
    const PwmTiming t60 = computePwmTiming(60000000UL, 1000UL);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.0f, t60.clkdiv);
    TEST_ASSERT_EQUAL_UINT16(59999, t60.wrap);

    // At 125 MHz, 1 kHz PWM -> clkdiv > 1.0, wrap = 65534
    const PwmTiming t125 = computePwmTiming(125000000UL, 1000UL);
    TEST_ASSERT_GREATER_OR_EQUAL_FLOAT(1.0f, t125.clkdiv);
    TEST_ASSERT_EQUAL_UINT16(65534, t125.wrap);
    const float actual_hz = 125000000.0f / (t125.clkdiv * (t125.wrap + 1U));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 1000.0f, actual_hz);

    // Duty scaling: 0 -> 0, 65535 -> wrap + 1 (true 100% DC HIGH), mid -> ~half
    TEST_ASSERT_EQUAL_UINT16(0, scaleDutyToWrap(0, t60.wrap));
    TEST_ASSERT_EQUAL_UINT16(60000, scaleDutyToWrap(65535, t60.wrap));
    TEST_ASSERT_UINT16_WITHIN(2, 30000, scaleDutyToWrap(32768, t60.wrap));
    TEST_ASSERT_GREATER_THAN_UINT16(0, scaleDutyToWrap(1, t60.wrap));
}

void test_idle_power_tracker_dormant_gating() {
    IdlePowerTracker tracker;
    tracker.init(5000, 1000);

    // Before 5000 ms grace expires -> must NOT enter dormant
    TEST_ASSERT_FALSE(tracker.shouldEnterDormant(true, true, false, false, 5999));

    // At 5000 ms idle, all OFF, inputs settled, flash clean, no USB -> enter dormant!
    TEST_ASSERT_TRUE(tracker.shouldEnterDormant(true, true, false, false, 6000));

    // Any blocker prevents dormant:
    TEST_ASSERT_FALSE(tracker.shouldEnterDormant(false, true, false, false, 6000)); // light ON or fading
    TEST_ASSERT_FALSE(tracker.shouldEnterDormant(true, false, false, false, 6000)); // button held/bouncing
    TEST_ASSERT_FALSE(tracker.shouldEnterDormant(true, true,  true,  false, 6000)); // flash save pending
    TEST_ASSERT_FALSE(tracker.shouldEnterDormant(true, true,  false, true,  6000)); // USB host connected

    // Activity resets idle timer (wrap-safe across 32-bit rollover)
    tracker.notifyActivity(0xFFFFFF00UL);
    TEST_ASSERT_FALSE(tracker.shouldEnterDormant(true, true, false, false, 0x00001000UL));
    TEST_ASSERT_TRUE(tracker.shouldEnterDormant(true, true, false, false, 0x00001288UL));
}

void test_millis_wraparound_safety() {
    DebouncedInput btn;
    const uint32_t start = 0xFFFFFFF0UL;
    btn.init(true, 30, start);

    // Press right before 32-bit millis() wraparound
    TEST_ASSERT_EQUAL(Edge::None, btn.update(false, 0xFFFFFFF5UL));
    TEST_ASSERT_EQUAL(Edge::None, btn.update(false, 0x00000010UL)); // +27 ms
    TEST_ASSERT_EQUAL(Edge::Falling, btn.update(false, 0x00000013UL)); // +30 ms
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_boots_off_regardless_of_external_switch_position);
    RUN_TEST(test_push_button_toggles_on_press_only_and_rejects_bounce);
    RUN_TEST(test_external_switch_toggles_on_both_edges_and_3way_with_pushbutton);
    RUN_TEST(test_rotation_ignored_while_off_and_no_stale_jump_on_turn_on);
    RUN_TEST(test_rotation_clamps_from_low_to_max_with_monotonic_gamma_pwm);
    RUN_TEST(test_smooth_fade_ramps_to_target);
    RUN_TEST(test_flash_codec_crc_and_debounced_save_scheduler);
    RUN_TEST(test_encoder_invert_direction);
    RUN_TEST(test_pwm_timing_and_duty_scaling);
    RUN_TEST(test_idle_power_tracker_dormant_gating);
    RUN_TEST(test_millis_wraparound_safety);
    return UNITY_END();
}
