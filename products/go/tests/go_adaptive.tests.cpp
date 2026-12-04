/**
 * Host tests for the fork's adaptive power policy and motion classifier.
 */
#include <catch2/catch_test_macros.hpp>

#include <cstring>

#include "accel/motion_detector.h"
#include "go_adaptive.h"
#include "tests/fake_config_store.h"

namespace {

AdaptiveContext portable_ctx(int base_s = 10) {
  AdaptiveContext ctx;
  ctx.base_interval_s = base_s;
  ctx.mode = OperatingMode::Portable;
  return ctx;
}

MeasuresAGo pm25(float value) {
  MeasuresAGo m{};
  m.pm_a.pm_25 = value;
  return m;
}

MeasuresAGo co2(int value) {
  MeasuresAGo m{};
  m.co2.co2 = value;
  return m;
}

AccelReading sample(int16_t x, int16_t y, int16_t z) {
  AccelReading r;
  r.x_mg = x;
  r.y_mg = y;
  r.z_mg = z;
  return r;
}

} // namespace

// ---------------------------------------------------------------------------
// Settings
// ---------------------------------------------------------------------------

TEST_CASE("adaptive settings: defaults are valid, opt-in, and keep offline logging on",
          "[adaptive][settings]") {
  const AdaptiveSettings s;
  REQUIRE(is_adaptive_settings_valid(s));
  CHECK(s.pm_interval_s == 0);
  CHECK(s.other_interval_s == 0);
  CHECK(s.offline_log == 1);
  CHECK(s.motion == 0);
  CHECK(s.auto_mode == 0);
  CHECK(s.variance == 0);
}

TEST_CASE("adaptive settings: field table has unique keys within NVS limits",
          "[adaptive][settings]") {
  size_t count = 0;
  const AdaptiveField *fields = adaptive_fields(count);
  REQUIRE(count == 17);
  for (size_t i = 0; i < count; ++i) {
    CAPTURE(fields[i].ble_key);
    CHECK(std::strncmp(fields[i].ble_key, "x_", 2) == 0);
    CHECK(std::strlen(fields[i].nvs_key) <= 15);
    CHECK(find_adaptive_field(fields[i].ble_key) == &fields[i]);
    const AdaptiveSettings defaults;
    CHECK(defaults.*(fields[i].member) >= fields[i].min);
    CHECK(defaults.*(fields[i].member) <= fields[i].max);
    for (size_t j = i + 1; j < count; ++j) {
      CHECK(std::strcmp(fields[i].ble_key, fields[j].ble_key) != 0);
      CHECK(std::strcmp(fields[i].nvs_key, fields[j].nvs_key) != 0);
    }
  }
  CHECK(find_adaptive_field("meas_int") == nullptr);
  CHECK(find_adaptive_field(nullptr) == nullptr);
}

TEST_CASE("adaptive settings: round-trip through the config store", "[adaptive][settings]") {
  FakeConfigStore store;
  AdaptiveSettings in;
  in.pm_interval_s = 300;
  in.other_interval_s = 30;
  in.offline_log = 0;
  in.motion = 1;
  in.auto_mode = 1;
  in.variance = 1;
  in.variance_pct = 10;
  REQUIRE(stage_adaptive_settings(store, in));
  const AdaptiveSettings out = load_adaptive_settings(store);
  CHECK(out.equals(in));
}

TEST_CASE("adaptive settings: invalid stored values fall back to defaults",
          "[adaptive][settings]") {
  FakeConfigStore store;
  REQUIRE(store.set_int("x_movp", 500) == ConfigStoreResult::OK); // max is 100
  REQUIRE(store.set_int("x_pmi", 120) == ConfigStoreResult::OK);
  const AdaptiveSettings out = load_adaptive_settings(store);
  CHECK(out.moving_pct == AdaptiveSettings{}.moving_pct);
  CHECK(out.pm_interval_s == 120);
}

TEST_CASE("adaptive settings: staging rejects out-of-range values", "[adaptive][settings]") {
  FakeConfigStore store;
  AdaptiveSettings bad;
  bad.still_pct = 50; // min is 100
  CHECK_FALSE(is_adaptive_settings_valid(bad));
  CHECK_FALSE(stage_adaptive_settings(store, bad));
}

// ---------------------------------------------------------------------------
// Interval scaling
// ---------------------------------------------------------------------------

TEST_CASE("scale_interval_ms: floors at 3 s, never below the base, caps at one hour",
          "[adaptive][policy]") {
  CHECK(scale_interval_ms(10000, 500) == 5000);
  CHECK(scale_interval_ms(10000, 100) == 3000);       // 1 s floored to 3 s
  CHECK(scale_interval_ms(2000, 100) == 2000);        // base below the floor is kept
  CHECK(scale_interval_ms(1800000, 3000) == 3600000); // capped
  CHECK(scale_interval_ms(60000, 3000) == 180000);
}

TEST_CASE("policy: group overrides replace meas_int only in Portable and Stationary",
          "[adaptive][policy]") {
  AdaptivePolicy policy;
  AdaptiveContext ctx = portable_ctx(10);
  ctx.settings.pm_interval_s = 120;
  policy.configure(ctx);
  CHECK(policy.interval_ms(ScheduledGroup::Pm) == 120000);
  CHECK(policy.interval_ms(ScheduledGroup::Other) == 10000);

  ctx.mode = OperatingMode::Stationary;
  policy.configure(ctx);
  CHECK(policy.interval_ms(ScheduledGroup::Pm) == 120000);

  ctx.mode = OperatingMode::Offline;
  ctx.base_interval_s = 300;
  policy.configure(ctx);
  CHECK(policy.interval_ms(ScheduledGroup::Pm) == 300000);
  CHECK(policy.interval_ms(ScheduledGroup::Other) == 300000);
}

TEST_CASE("policy: motion scales both groups and is ignored while disabled",
          "[adaptive][policy][motion]") {
  AdaptivePolicy policy;
  AdaptiveContext ctx = portable_ctx(60);
  policy.configure(ctx);
  CHECK_FALSE(policy.on_motion(MotionState::Moving, 1000));
  CHECK(policy.interval_ms(ScheduledGroup::Pm) == 60000);

  ctx.settings.motion = 1;
  policy.configure(ctx);
  REQUIRE(policy.on_motion(MotionState::Moving, 1000));
  CHECK(policy.interval_ms(ScheduledGroup::Pm) == 30000);
  CHECK(policy.interval_ms(ScheduledGroup::Other) == 30000);

  REQUIRE(policy.on_motion(MotionState::Still, 2000));
  CHECK(policy.interval_ms(ScheduledGroup::Pm) == 180000);
  CHECK_FALSE(policy.on_motion(MotionState::Still, 3000)); // no change

  ctx.settings.motion = 0;
  policy.configure(ctx);
  CHECK(policy.motion() == MotionState::Unknown);
  CHECK(policy.interval_ms(ScheduledGroup::Pm) == 60000);
}

TEST_CASE("policy: explicit context evaluation uses live settings with current motion",
          "[adaptive][policy]") {
  AdaptivePolicy policy;
  AdaptiveContext ctx = portable_ctx(60);
  ctx.settings.motion = 1;
  policy.configure(ctx);
  REQUIRE(policy.on_motion(MotionState::Moving, 0));
  AdaptiveContext live = ctx;
  live.base_interval_s = 120;
  CHECK(policy.interval_ms(ScheduledGroup::Pm, live) == 60000);
}

// ---------------------------------------------------------------------------
// Variance
// ---------------------------------------------------------------------------

TEST_CASE("variance: a significant PM2.5 jump speeds up only the PM group, then relaxes",
          "[adaptive][policy][variance]") {
  AdaptivePolicy policy;
  AdaptiveContext ctx = portable_ctx(60);
  ctx.settings.variance = 1;
  ctx.settings.variance_pct = 25;
  ctx.settings.variance_hold_s = 60;
  policy.configure(ctx);

  CHECK_FALSE(policy.on_measurement(true, true, pm25(10.0f), 0));    // baseline
  CHECK_FALSE(policy.on_measurement(true, true, pm25(12.0f), 1000)); // below 5 ug/m3
  REQUIRE(policy.on_measurement(true, false, pm25(40.0f), 2000));
  CHECK(policy.interval_ms(ScheduledGroup::Pm) == 15000);
  CHECK(policy.interval_ms(ScheduledGroup::Other) == 60000);

  // Stable readings inside the hold keep the fast cadence.
  CHECK_FALSE(policy.on_measurement(true, false, pm25(41.0f), 30000));
  CHECK(policy.interval_ms(ScheduledGroup::Pm) == 15000);

  // After the hold each stable reading doubles the interval back to base.
  REQUIRE(policy.on_measurement(true, false, pm25(41.0f), 63000));
  CHECK(policy.interval_ms(ScheduledGroup::Pm) == 30000);
  REQUIRE(policy.on_measurement(true, false, pm25(41.0f), 80000));
  CHECK(policy.interval_ms(ScheduledGroup::Pm) == 60000);
  CHECK_FALSE(policy.on_measurement(true, false, pm25(41.0f), 90000));
}

TEST_CASE("variance: relative threshold suppresses noise at high concentrations",
          "[adaptive][policy][variance]") {
  AdaptivePolicy policy;
  AdaptiveContext ctx = portable_ctx(60);
  ctx.settings.variance = 1;
  ctx.settings.co2_delta = 50;
  ctx.settings.relative_pct = 20;
  policy.configure(ctx);
  policy.on_measurement(false, true, co2(2000), 0);
  CHECK_FALSE(policy.on_measurement(false, true, co2(2300), 1000)); // 300 < 20% of 2000
  REQUIRE(policy.on_measurement(false, true, co2(2900), 2000));     // 600 > 20% of 2300
  CHECK(policy.interval_ms(ScheduledGroup::Other) < 60000);
}

TEST_CASE("variance: invalid readings neither trigger nor reset the baseline",
          "[adaptive][policy][variance]") {
  VarianceTracker v;
  CHECK_FALSE(v.update(10.0f, true, 5.0f, 20, 25, 60000, 0));
  CHECK_FALSE(v.update(-1.0f, false, 5.0f, 20, 25, 60000, 1000));
  CHECK(v.update(40.0f, true, 5.0f, 20, 25, 60000, 2000));
  CHECK(v.factor_permille() == 250);
}

TEST_CASE("variance: disabled policy ignores measurements", "[adaptive][policy][variance]") {
  AdaptivePolicy policy;
  policy.configure(portable_ctx(60));
  policy.on_measurement(true, true, pm25(1.0f), 0);
  CHECK_FALSE(policy.on_measurement(true, true, pm25(500.0f), 1000));
  CHECK(policy.interval_ms(ScheduledGroup::Pm) == 60000);
}

// ---------------------------------------------------------------------------
// GPS and mode decisions
// ---------------------------------------------------------------------------

TEST_CASE("policy: motion gates GPS unless it is Always Off or motion is unknown",
          "[adaptive][policy][gps]") {
  AdaptivePolicy policy;
  AdaptiveContext ctx = portable_ctx();
  ctx.settings.motion = 1;
  policy.configure(ctx);
  bool active = false;
  CHECK_FALSE(policy.gps_override(GpsMode::AlwaysOn, active)); // unknown motion

  policy.on_motion(MotionState::Moving, 0);
  REQUIRE(policy.gps_override(GpsMode::OnWhenTracking, active));
  CHECK(active);
  CHECK_FALSE(policy.gps_override(GpsMode::AlwaysOff, active));

  policy.on_motion(MotionState::Still, 1000);
  REQUIRE(policy.gps_override(GpsMode::AlwaysOn, active));
  CHECK_FALSE(active);

  ctx.settings.motion_gps = 0;
  policy.configure(ctx);
  CHECK_FALSE(policy.gps_override(GpsMode::AlwaysOn, active));
}

TEST_CASE("policy: Stationary probe needs auto mode, stillness, saved Wi-Fi and no phone",
          "[adaptive][policy][auto]") {
  AdaptivePolicy policy;
  AdaptiveContext ctx = portable_ctx();
  ctx.settings.motion = 1;
  ctx.settings.auto_mode = 1;
  ctx.settings.auto_still_s = 600;
  policy.configure(ctx);
  policy.on_motion(MotionState::Still, 1000);

  CHECK_FALSE(policy.should_probe_stationary(500000, false, false, true)); // still too short
  CHECK(policy.should_probe_stationary(601000, false, false, true));
  CHECK_FALSE(policy.should_probe_stationary(601000, true, false, true));   // phone connected
  CHECK_FALSE(policy.should_probe_stationary(601000, false, true, true));   // tracking
  CHECK_FALSE(policy.should_probe_stationary(601000, false, false, false)); // nothing saved

  policy.on_motion(MotionState::Moving, 602000);
  CHECK_FALSE(policy.should_probe_stationary(2000000, false, false, true));

  ctx.settings.auto_mode = 0;
  policy.configure(ctx);
  policy.on_motion(MotionState::Still, 0);
  CHECK_FALSE(policy.should_probe_stationary(10000000, false, false, true));
}

TEST_CASE("policy: automatic Stationary returns to Portable on movement or a long outage",
          "[adaptive][policy][auto]") {
  AdaptivePolicy policy;
  AdaptiveContext ctx = portable_ctx();
  ctx.mode = OperatingMode::Stationary;
  ctx.settings.motion = 1;
  ctx.settings.auto_mode = 1;
  ctx.settings.auto_wifi_lost_s = 120;
  policy.configure(ctx);

  CHECK_FALSE(policy.should_return_portable(1000000, 0));
  CHECK_FALSE(policy.should_return_portable(100000, 1));
  CHECK(policy.should_return_portable(121001, 1000));
  policy.on_motion(MotionState::Moving, 5000);
  CHECK(policy.should_return_portable(6000, 0));

  ctx.settings.auto_mode = 0;
  policy.configure(ctx);
  CHECK_FALSE(policy.should_return_portable(10000000, 1));
}

TEST_CASE("offline_log_wanted: Portable without a phone or user session", "[adaptive][olog]") {
  AdaptiveSettings s;
  CHECK(offline_log_wanted(s, OperatingMode::Portable, false, false));
  CHECK_FALSE(offline_log_wanted(s, OperatingMode::Portable, true, false));
  CHECK_FALSE(offline_log_wanted(s, OperatingMode::Portable, false, true));
  CHECK_FALSE(offline_log_wanted(s, OperatingMode::Stationary, false, false));
  CHECK_FALSE(offline_log_wanted(s, OperatingMode::Offline, false, false));
  s.offline_log = 0;
  CHECK_FALSE(offline_log_wanted(s, OperatingMode::Portable, false, false));
}

// ---------------------------------------------------------------------------
// Motion detector
// ---------------------------------------------------------------------------

TEST_CASE("motion detector: quiet samples become Still after the configured time",
          "[adaptive][motion]") {
  MotionDetector::Config cfg;
  cfg.still_after_ms = 10000;
  MotionDetector d(cfg);
  uint32_t t = 0;
  bool changed = false;
  for (; t < 9800; t += 200) {
    changed |= d.update(sample(5, -8, 3), t);
  }
  CHECK_FALSE(changed);
  CHECK(d.state() == MotionState::Unknown);
  for (; t <= 10400; t += 200) {
    changed |= d.update(sample(5, -8, 3), t);
  }
  CHECK(changed);
  CHECK(d.state() == MotionState::Still);
}

TEST_CASE("motion detector: sustained activity becomes Moving, isolated bumps do not",
          "[adaptive][motion]") {
  MotionDetector d(MotionDetector::Config{});
  uint32_t t = 0;
  // Single bumps every few seconds stay below the window threshold.
  for (int i = 0; i < 50; ++i, t += 200) {
    const bool bump = i % 15 == 0;
    d.update(bump ? sample(300, 0, 0) : sample(10, 10, 10), t);
  }
  CHECK(d.state() != MotionState::Moving);
  // Walking: most polls see > 60 mg of dynamic acceleration.
  bool moved = false;
  for (int i = 0; i < 10; ++i, t += 200) {
    moved |= d.update(sample(i % 2 ? 150 : -120, 40, 90), t);
  }
  CHECK(moved);
  CHECK(d.state() == MotionState::Moving);
}

TEST_CASE("motion detector: Moving decays to Still only after quiet time", "[adaptive][motion]") {
  MotionDetector::Config cfg;
  cfg.still_after_ms = 30000;
  MotionDetector d(cfg);
  uint32_t t = 0;
  for (int i = 0; i < 10; ++i, t += 200) {
    d.update(sample(200, 0, 0), t);
  }
  REQUIRE(d.state() == MotionState::Moving);
  // The window drains, then 30 s of quiet are required.
  for (; t < 20000; t += 200) {
    d.update(sample(0, 0, 0), t);
  }
  CHECK(d.state() == MotionState::Moving);
  for (; t < 40000; t += 200) {
    d.update(sample(0, 0, 0), t);
  }
  CHECK(d.state() == MotionState::Still);
}

TEST_CASE("motion detector: clipped samples count as activity, invalid ones are ignored",
          "[adaptive][motion]") {
  MotionDetector d(MotionDetector::Config{});
  AccelReading clipped = sample(0, 0, 0);
  clipped.clipped = true;
  uint32_t t = 0;
  for (int i = 0; i < 6; ++i, t += 200) {
    d.update(clipped, t);
  }
  CHECK(d.state() == MotionState::Moving);
  CHECK_FALSE(d.update(AccelReading{}, t));
}

TEST_CASE("motion detector: a long sample gap restarts the activity window", "[adaptive][motion]") {
  MotionDetector d(MotionDetector::Config{});
  uint32_t t = 0;
  for (int i = 0; i < 5; ++i, t += 200) {
    d.update(sample(200, 0, 0), t);
  }
  CHECK(d.active_in_window() == 5);
  d.update(sample(200, 0, 0), t + 10000);
  CHECK(d.active_in_window() == 1);
}
