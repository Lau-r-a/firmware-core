/**
 * AirGradient Go -- adaptive power settings and measurement policy (fork)
 *
 * CC BY-SA 4.0 Attribution-ShareAlike 4.0 International License
 */
#include "go_adaptive.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "ag_log.h"
#include "config_store.h"

static constexpr const char *TAG = "Adaptive";

namespace {

constexpr AdaptiveField FIELDS[] = {
    {"x_pm_int", "x_pmi", 0, 3600, &AdaptiveSettings::pm_interval_s},
    {"x_oth_int", "x_oti", 0, 3600, &AdaptiveSettings::other_interval_s},
    {"x_olog", "x_olog", 0, 1, &AdaptiveSettings::offline_log},
    {"x_mot", "x_mot", 0, 1, &AdaptiveSettings::motion},
    {"x_mov_pct", "x_movp", 10, 100, &AdaptiveSettings::moving_pct},
    {"x_still_pct", "x_stlp", 100, 1000, &AdaptiveSettings::still_pct},
    {"x_still_s", "x_stls", 10, 3600, &AdaptiveSettings::still_after_s},
    {"x_mgps", "x_mgps", 0, 1, &AdaptiveSettings::motion_gps},
    {"x_auto", "x_auto", 0, 1, &AdaptiveSettings::auto_mode},
    {"x_auto_s", "x_autos", 60, 86400, &AdaptiveSettings::auto_still_s},
    {"x_wlost_s", "x_wlost", 30, 3600, &AdaptiveSettings::auto_wifi_lost_s},
    {"x_var", "x_var", 0, 1, &AdaptiveSettings::variance},
    {"x_var_pct", "x_varp", 5, 100, &AdaptiveSettings::variance_pct},
    {"x_var_hold", "x_varh", 10, 3600, &AdaptiveSettings::variance_hold_s},
    {"x_pm_d", "x_pmd", 1, 500, &AdaptiveSettings::pm25_delta},
    {"x_co2_d", "x_co2d", 5, 2000, &AdaptiveSettings::co2_delta},
    {"x_rel", "x_rel", 1, 100, &AdaptiveSettings::relative_pct},
};

constexpr size_t FIELD_COUNT = sizeof(FIELDS) / sizeof(FIELDS[0]);

constexpr uint32_t MAX_INTERVAL_MS = 3600u * 1000u;

size_t index_of(ScheduledGroup group) { return static_cast<size_t>(group); }

} // namespace

// ---------------------------------------------------------------------------
// Settings
// ---------------------------------------------------------------------------

bool AdaptiveSettings::equals(const AdaptiveSettings &other) const {
  for (const auto &f : FIELDS) {
    if (this->*f.member != other.*f.member) {
      return false;
    }
  }
  return true;
}

const AdaptiveField *adaptive_fields(size_t &count) {
  count = FIELD_COUNT;
  return FIELDS;
}

const AdaptiveField *find_adaptive_field(const char *ble_key) {
  if (ble_key == nullptr) {
    return nullptr;
  }
  for (const auto &f : FIELDS) {
    if (std::strcmp(f.ble_key, ble_key) == 0) {
      return &f;
    }
  }
  return nullptr;
}

bool is_adaptive_settings_valid(const AdaptiveSettings &settings) {
  for (const auto &f : FIELDS) {
    const int v = settings.*f.member;
    if (v < f.min || v > f.max) {
      return false;
    }
  }
  return true;
}

AdaptiveSettings load_adaptive_settings(ConfigStore &store) {
  AdaptiveSettings settings;
  for (const auto &f : FIELDS) {
    int v = 0;
    if (store.get_int(f.nvs_key, v) == ConfigStoreResult::OK && v >= f.min && v <= f.max) {
      settings.*f.member = v;
    }
  }
  return settings;
}

bool stage_adaptive_settings(ConfigStore &store, const AdaptiveSettings &settings) {
  if (!is_adaptive_settings_valid(settings)) {
    return false;
  }
  for (const auto &f : FIELDS) {
    if (store.set_int(f.nvs_key, settings.*f.member) != ConfigStoreResult::OK) {
      return false;
    }
  }
  return true;
}

void print_adaptive_settings(const AdaptiveSettings &settings) {
  AG_LOGI(TAG,
          "intervals pm=%d other=%d (0=meas_int); offline_log=%d; motion=%d moving=%d%% "
          "still=%d%% still_after=%ds gps=%d; auto=%d still=%ds wifi_lost=%ds; variance=%d "
          "fast=%d%% hold=%ds pm25_d=%d co2_d=%d rel=%d%%",
          settings.pm_interval_s, settings.other_interval_s, settings.offline_log,
          settings.motion, settings.moving_pct, settings.still_pct, settings.still_after_s,
          settings.motion_gps, settings.auto_mode, settings.auto_still_s,
          settings.auto_wifi_lost_s, settings.variance, settings.variance_pct,
          settings.variance_hold_s, settings.pm25_delta, settings.co2_delta,
          settings.relative_pct);
}

const char *motion_state_name(MotionState state) {
  switch (state) {
  case MotionState::Unknown:
    return "unknown";
  case MotionState::Still:
    return "still";
  case MotionState::Moving:
    return "moving";
  }
  return "unknown";
}

// ---------------------------------------------------------------------------
// Variance
// ---------------------------------------------------------------------------

void VarianceTracker::reset() { *this = VarianceTracker{}; }

bool VarianceTracker::update(float value, bool valid, float abs_threshold, int relative_pct,
                             int fast_pct, uint32_t hold_ms, uint32_t now_ms) {
  if (!valid || !std::isfinite(value)) {
    return tick(now_ms);
  }
  bool significant = false;
  if (_has_prev) {
    const float delta = std::fabs(value - _prev);
    const float relative = std::fabs(_prev) * static_cast<float>(relative_pct) / 100.0f;
    // Both bounds must be crossed: absolute filters noise at low
    // concentrations, relative filters it at high concentrations.
    significant = delta >= abs_threshold && delta >= relative;
  }
  _prev = value;
  _has_prev = true;

  const uint16_t before = _factor_permille;
  if (significant) {
    _factor_permille = static_cast<uint16_t>(std::clamp(fast_pct, 1, 100) * 10);
    _hold_until_ms = now_ms + hold_ms;
    _holding = true;
    return _factor_permille != before;
  }
  if (_holding && static_cast<int32_t>(now_ms - _hold_until_ms) >= 0) {
    _holding = false;
  }
  if (!_holding && _factor_permille < 1000) {
    // Relax gradually: each stable reading after the hold doubles the interval.
    _factor_permille = static_cast<uint16_t>(std::min<uint32_t>(1000, _factor_permille * 2u));
  }
  return _factor_permille != before;
}

bool VarianceTracker::tick(uint32_t now_ms) {
  if (_holding && static_cast<int32_t>(now_ms - _hold_until_ms) >= 0) {
    _holding = false;
  }
  return false; // Relaxation happens on readings, so a tick never changes the factor.
}

// ---------------------------------------------------------------------------
// Policy
// ---------------------------------------------------------------------------

uint32_t scale_interval_ms(uint32_t base_ms, uint32_t factor_permille) {
  uint64_t scaled = (static_cast<uint64_t>(base_ms) * factor_permille + 500) / 1000;
  const uint32_t floor_ms = std::min<uint32_t>(base_ms, ADAPTIVE_MIN_INTERVAL_S * 1000);
  scaled = std::max<uint64_t>(scaled, floor_ms);
  scaled = std::min<uint64_t>(scaled, std::max(base_ms, MAX_INTERVAL_MS));
  return static_cast<uint32_t>(scaled);
}

void AdaptivePolicy::configure(const AdaptiveContext &ctx) {
  const bool variance_was_on = _ctx.settings.variance != 0;
  _ctx = ctx;
  if (!adaptive_mode() || _ctx.settings.variance == 0 || !variance_was_on) {
    for (auto &v : _variance) {
      v.reset();
    }
  }
  if (!adaptive_mode() || _ctx.settings.motion == 0) {
    _motion = MotionState::Unknown;
    _motion_since_ms = 0;
  }
}

bool AdaptivePolicy::adaptive_mode(const AdaptiveContext &ctx) {
  return ctx.mode == OperatingMode::Portable || ctx.mode == OperatingMode::Stationary;
}

bool AdaptivePolicy::adaptive_mode() const { return adaptive_mode(_ctx); }

bool AdaptivePolicy::on_motion(MotionState state, uint32_t now_ms) {
  if (!adaptive_mode() || _ctx.settings.motion == 0) {
    return false;
  }
  if (state == _motion) {
    return false;
  }
  AG_LOGI(TAG, "motion: %s -> %s", motion_state_name(_motion), motion_state_name(state));
  _motion = state;
  _motion_since_ms = now_ms;
  return true;
}

uint32_t AdaptivePolicy::still_for_ms(uint32_t now_ms) const {
  if (_motion != MotionState::Still) {
    return 0;
  }
  return now_ms - _motion_since_ms;
}

bool AdaptivePolicy::on_measurement(bool pm_measured, bool other_measured, const MeasuresAGo &m,
                                    uint32_t now_ms) {
  if (!adaptive_mode() || _ctx.settings.variance == 0) {
    return false;
  }
  const auto &s = _ctx.settings;
  const uint32_t hold_ms = static_cast<uint32_t>(s.variance_hold_s) * 1000;
  bool changed = false;
  if (pm_measured) {
    changed |= _variance[index_of(ScheduledGroup::Pm)].update(
        m.pm_a.pm_25, m.pm_a.is_pm_25_valid(), static_cast<float>(s.pm25_delta), s.relative_pct,
        s.variance_pct, hold_ms, now_ms);
  }
  if (other_measured) {
    changed |= _variance[index_of(ScheduledGroup::Other)].update(
        static_cast<float>(m.co2.co2), m.co2.is_valid(), static_cast<float>(s.co2_delta),
        s.relative_pct, s.variance_pct, hold_ms, now_ms);
  }
  return changed;
}

bool AdaptivePolicy::tick(uint32_t now_ms) {
  bool changed = false;
  for (auto &v : _variance) {
    changed |= v.tick(now_ms);
  }
  return changed;
}

uint32_t AdaptivePolicy::base_interval_ms(ScheduledGroup group, const AdaptiveContext &ctx) {
  const int base_s = std::max(ctx.base_interval_s, 1);
  if (!adaptive_mode(ctx)) {
    return static_cast<uint32_t>(base_s) * 1000;
  }
  const int override_s =
      group == ScheduledGroup::Pm ? ctx.settings.pm_interval_s : ctx.settings.other_interval_s;
  return static_cast<uint32_t>(override_s > 0 ? override_s : base_s) * 1000;
}

uint16_t AdaptivePolicy::motion_factor_permille(const AdaptiveContext &ctx) const {
  if (!adaptive_mode(ctx) || ctx.settings.motion == 0) {
    return 1000;
  }
  switch (_motion) {
  case MotionState::Moving:
    return static_cast<uint16_t>(ctx.settings.moving_pct * 10);
  case MotionState::Still:
    return static_cast<uint16_t>(ctx.settings.still_pct * 10);
  case MotionState::Unknown:
    break;
  }
  return 1000;
}

uint16_t AdaptivePolicy::variance_factor_permille(ScheduledGroup group,
                                                  const AdaptiveContext &ctx) const {
  if (!adaptive_mode(ctx) || ctx.settings.variance == 0) {
    return 1000;
  }
  return _variance[index_of(group)].factor_permille();
}

uint16_t AdaptivePolicy::variance_factor_permille(ScheduledGroup group) const {
  return variance_factor_permille(group, _ctx);
}

uint32_t AdaptivePolicy::interval_ms(ScheduledGroup group, const AdaptiveContext &ctx) const {
  const uint32_t base = base_interval_ms(group, ctx);
  const uint32_t factor = static_cast<uint32_t>(motion_factor_permille(ctx)) *
                          variance_factor_permille(group, ctx) / 1000u;
  if (factor == 1000) {
    return base;
  }
  return scale_interval_ms(base, factor);
}

bool AdaptivePolicy::gps_override(GpsMode gps_mode, bool &active) const {
  if (!adaptive_mode() || _ctx.settings.motion == 0 || _ctx.settings.motion_gps == 0 ||
      gps_mode == GpsMode::AlwaysOff || _motion == MotionState::Unknown) {
    return false;
  }
  active = _motion == MotionState::Moving;
  return true;
}

bool AdaptivePolicy::should_probe_stationary(uint32_t now_ms, bool phone_connected, bool tracking,
                                             bool has_saved_wifi) const {
  if (_ctx.mode != OperatingMode::Portable || _ctx.settings.auto_mode == 0 ||
      _ctx.settings.motion == 0 || phone_connected || tracking || !has_saved_wifi) {
    return false;
  }
  return still_for_ms(now_ms) >= static_cast<uint32_t>(_ctx.settings.auto_still_s) * 1000;
}

bool AdaptivePolicy::should_return_portable(uint32_t now_ms, uint32_t wifi_down_since_ms) const {
  if (_ctx.mode != OperatingMode::Stationary || _ctx.settings.auto_mode == 0) {
    return false;
  }
  if (_ctx.settings.motion != 0 && _motion == MotionState::Moving) {
    return true;
  }
  if (wifi_down_since_ms == 0) {
    return false;
  }
  return (now_ms - wifi_down_since_ms) >= static_cast<uint32_t>(_ctx.settings.auto_wifi_lost_s) * 1000;
}
