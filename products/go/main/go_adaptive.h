/**
 * AirGradient Go -- adaptive power settings and measurement policy (fork)
 *
 * Pure application logic for:
 *   - per-sensor-group measurement intervals (PM vs CO2/climate/pressure)
 *   - motion-adaptive intervals and GPS gating
 *   - variance-adaptive intervals
 *   - automatic Portable <-> Stationary switching decisions
 *   - offline route logging while no phone is connected
 *
 * Nothing here touches hardware or RTOS; the orchestrator feeds inputs and
 * applies the outputs. See docs/adaptive_power.md.
 *
 * CC BY-SA 4.0 Attribution-ShareAlike 4.0 International License
 */
#ifndef GO_ADAPTIVE_H
#define GO_ADAPTIVE_H

#include <cstddef>
#include <cstdint>

#include "go_types.h"
#include "measures_types.h"

class ConfigStore;

// ---------------------------------------------------------------------------
// Settings
// ---------------------------------------------------------------------------

/// Fork-specific settings. Every field is an int so one descriptor table can
/// drive persistence, validation, BLE encoding, and diagnostics. Booleans use
/// 0/1. All adaptive behaviors default to off except offline logging.
struct AdaptiveSettings {
  int pm_interval_s = 0;        ///< PM (SPS30) interval; 0 = follow meas_int
  int other_interval_s = 0;     ///< CO2/T/RH/pressure interval; 0 = follow meas_int
  int offline_log = 1;          ///< Log route points while Portable has no phone
  int motion = 0;               ///< Motion-adaptive intervals
  int moving_pct = 50;          ///< Interval scale while moving (percent)
  int still_pct = 300;          ///< Interval scale while still (percent)
  int still_after_s = 60;       ///< Quiet time before the device counts as still
  int motion_gps = 1;           ///< With motion on: GPS only while moving
  int auto_mode = 0;            ///< Automatic Portable <-> Stationary switching
  int auto_still_s = 600;       ///< Still time before probing for saved Wi-Fi
  int auto_wifi_lost_s = 120;   ///< Wi-Fi outage before returning to Portable
  int variance = 0;             ///< Variance-adaptive intervals
  int variance_pct = 25;        ///< Interval scale after a significant change
  int variance_hold_s = 120;    ///< How long the fast cadence is held
  int pm25_delta = 5;           ///< Absolute PM2.5 change (ug/m3) counted as significant
  int co2_delta = 50;           ///< Absolute CO2 change (ppm) counted as significant
  int relative_pct = 20;        ///< Relative change (percent) counted as significant

  bool equals(const AdaptiveSettings &other) const;
};

/// Descriptor for one AdaptiveSettings field.
struct AdaptiveField {
  const char *ble_key; ///< Key on the BLE Config characteristic (prefixed "x_")
  const char *nvs_key; ///< NVS key (<= 15 chars)
  int min;
  int max;
  int AdaptiveSettings::*member;
};

/// All adaptive fields, in a stable order.
const AdaptiveField *adaptive_fields(size_t &count);
/// Field by BLE key, or nullptr.
const AdaptiveField *find_adaptive_field(const char *ble_key);
bool is_adaptive_settings_valid(const AdaptiveSettings &settings);
/// Load; missing or out-of-range values keep their defaults.
AdaptiveSettings load_adaptive_settings(ConfigStore &store);
/// Stage every field in the store. The caller commits.
bool stage_adaptive_settings(ConfigStore &store, const AdaptiveSettings &settings);
void print_adaptive_settings(const AdaptiveSettings &settings);

// ---------------------------------------------------------------------------
// Motion
// ---------------------------------------------------------------------------

enum class MotionState : uint8_t { Unknown = 0, Still = 1, Moving = 2 };

const char *motion_state_name(MotionState state);

// ---------------------------------------------------------------------------
// Scheduler
// ---------------------------------------------------------------------------

/// Two independently timed sensor groups. TVOC/NOx is not scheduled here:
/// the SGP41 gas-index algorithm needs its own fixed sampler cadence.
enum class ScheduledGroup : uint8_t { Pm = 0, Other = 1 };
constexpr size_t SCHEDULED_GROUP_COUNT = 2;

// ---------------------------------------------------------------------------
// Variance tracking
// ---------------------------------------------------------------------------

/// Detects significant changes in one metric and owns a speed-up factor
/// (per mille: 1000 = base interval, lower = faster).
class VarianceTracker {
public:
  /// Feed a new value. Invalid values are ignored. Returns true when the
  /// factor changed.
  bool update(float value, bool valid, float abs_threshold, int relative_pct, int fast_pct,
              uint32_t hold_ms, uint32_t now_ms);
  /// Let the hold expire without a new reading (called on each tick).
  bool tick(uint32_t now_ms);
  uint16_t factor_permille() const { return _factor_permille; }
  void reset();

private:
  bool _has_prev = false;
  float _prev = 0.0f;
  uint16_t _factor_permille = 1000;
  uint32_t _hold_until_ms = 0;
  bool _holding = false;
};

// ---------------------------------------------------------------------------
// Policy
// ---------------------------------------------------------------------------

/// Inputs that change rarely; supplied together whenever they change.
struct AdaptiveContext {
  AdaptiveSettings settings{};
  int base_interval_s = 10; ///< GoSettings::active_measure_interval_seconds()
  OperatingMode mode = OperatingMode::Portable;
};

/// Minimum interval adaptive scaling may produce (never below the base).
constexpr uint32_t ADAPTIVE_MIN_INTERVAL_S = 3;

class AdaptivePolicy {
public:
  void configure(const AdaptiveContext &ctx);
  const AdaptiveContext &context() const { return _ctx; }

  /// Motion input. Returns true when intervals or GPS gating may change.
  bool on_motion(MotionState state, uint32_t now_ms);
  MotionState motion() const { return _motion; }
  /// Milliseconds the device has been continuously Still, 0 otherwise.
  uint32_t still_for_ms(uint32_t now_ms) const;

  /// Variance input from a completed scheduled measurement. Only the groups
  /// that were read are evaluated. Returns true when an interval changed.
  bool on_measurement(bool pm_measured, bool other_measured, const MeasuresAGo &m,
                      uint32_t now_ms);
  /// Expire variance holds. Returns true when an interval changed.
  bool tick(uint32_t now_ms);

  /// Effective interval for a scheduled group under the configured context.
  uint32_t interval_ms(ScheduledGroup group) const { return interval_ms(group, _ctx); }
  /// Effective interval for an explicit context, combined with the current
  /// motion and variance state. Lets callers use live settings directly.
  uint32_t interval_ms(ScheduledGroup group, const AdaptiveContext &ctx) const;

  /// Adaptive features apply only in Portable and Stationary.
  bool adaptive_mode() const;

  /// GPS gating. Returns true and sets `active` when motion overrides the
  /// GPS setting; returns false when the normal GPS rule applies.
  bool gps_override(GpsMode gps_mode, bool &active) const;

  /// Whether the device should probe for saved Wi-Fi to enter Stationary.
  bool should_probe_stationary(uint32_t now_ms, bool phone_connected, bool tracking,
                               bool has_saved_wifi) const;
  /// Whether an automatic Stationary session should return to Portable.
  bool should_return_portable(uint32_t now_ms, uint32_t wifi_down_since_ms) const;

  uint16_t variance_factor_permille(ScheduledGroup group) const;

private:
  static bool adaptive_mode(const AdaptiveContext &ctx);
  static uint32_t base_interval_ms(ScheduledGroup group, const AdaptiveContext &ctx);
  uint16_t motion_factor_permille(const AdaptiveContext &ctx) const;
  uint16_t variance_factor_permille(ScheduledGroup group, const AdaptiveContext &ctx) const;

  AdaptiveContext _ctx{};
  MotionState _motion = MotionState::Unknown;
  uint32_t _motion_since_ms = 0;
  VarianceTracker _variance[SCHEDULED_GROUP_COUNT];
};

/// Apply a per-mille factor with ADAPTIVE_MIN_INTERVAL_S floor and 3600 s cap.
uint32_t scale_interval_ms(uint32_t base_ms, uint32_t factor_permille);

// ---------------------------------------------------------------------------
// Offline logging
// ---------------------------------------------------------------------------

/// Decides whether a scheduled measurement belongs in an automatic offline
/// session (Portable, no phone, no user tracking session).
inline bool offline_log_wanted(const AdaptiveSettings &s, OperatingMode mode, bool phone_connected,
                               bool tracking_session) {
  return s.offline_log != 0 && mode == OperatingMode::Portable && !phone_connected &&
         !tracking_session;
}

/// An offline session closed less than this long ago is resumed instead of
/// starting a new one, so a flapping BLE link does not fragment the history.
constexpr uint32_t OFFLINE_SESSION_RESUME_WINDOW_MS = 5 * 60 * 1000;

#endif // GO_ADAPTIVE_H
