# Adaptive Power (Fork)

This fork adds battery-oriented behavior to the AirGradient Go: separate PM and
CO2/climate intervals, offline logging while no phone is connected, motion- and
variance-adaptive intervals, and automatic Portable/Stationary switching. This
document explains each behavior, its settings, and how it stays compatible with
the AirGradient app.

Everything except offline logging is off by default. With default settings, the
fork measures, schedules, and sleeps exactly like upstream, except that readings
taken in Portable without a connected phone are also written to History.

## Files

| File | Purpose |
|---|---|
| [`main/go_adaptive.h`](../main/go_adaptive.h) / [`go_adaptive.cpp`](../main/go_adaptive.cpp) | Settings table, interval policy, variance tracking, auto-mode decisions |
| [`main/accel/motion_detector.h`](../main/accel/motion_detector.h) / [`motion_detector.cpp`](../main/accel/motion_detector.cpp) | Moving/still classification from sparse accelerometer samples |
| [`main/accel/accel_service.cpp`](../main/accel/accel_service.cpp) | Motion polling on the existing accelerometer worker |
| [`main/go_orchestrator.cpp`](../main/go_orchestrator.cpp) | Group scheduling, offline sessions, GPS gating, mode switching |
| [`main/go_portable_provisioner.cpp`](../main/go_portable_provisioner.cpp) | Saved-Wi-Fi reachability probe from Portable |
| [`components/airgradient-wifi/services/wifi_manager.cpp`](../../../components/airgradient-wifi/services/wifi_manager.cpp) | One-shot probe scan that leaves the provisioning scan callback alone |
| [`tools/go_adaptive_cli.py`](../tools/go_adaptive_cli.py) | Read and change the settings over BLE |

Paths above are relative to `products/go/`.

## Where the Battery Goes

The ESP32-C5 stays awake in Portable and Stationary (dynamic frequency scaling
only), so the controllable loads are the peripherals:

| Load | Approximate draw | Controlled by |
|---|---|---|
| SPS30 PM fan | tens of mA while running | PM interval: the fan sleeps when the PM interval is at least `pm_sleep_threshold_ms` (20 s) |
| GPS acquisition | tens of mA while tracking | GPS mode, or motion gating |
| BLE / Wi-Fi radios | mode-dependent | Operating mode |
| S12 / SCD4x CO2, SHT40, pressure | low | Other-group interval (small effect) |
| SGP41 heater | a few mA, continuous | Not scheduled; see below |

The PM interval and GPS gating are therefore the largest levers. A longer
CO2/climate interval saves comparatively little energy but reduces I2C traffic
and route-file growth.

The SGP41 VOC/NOx gas-index algorithm requires a fixed sampling cadence with the
heater conditioned between samples. Sparse sampling would invalidate the indices
and restart the 12-hour learning period, so the gas sampler keeps its upstream
10-second cadence and is not part of the scheduler.

## Settings

All settings persist in NVS alongside the stock settings and reset with Factory
Reset. On BLE they use the `x_` keys below; see [Configuration](#configuration).

| BLE key | Default | Range | Meaning |
|---|---|---|---|
| `x_pm_int` | `0` | 0–3600 s | PM interval; `0` follows `meas_int` |
| `x_oth_int` | `0` | 0–3600 s | CO2, temperature/humidity, and pressure interval; `0` follows `meas_int` |
| `x_olog` | `1` | 0/1 | Offline logging while Portable has no phone |
| `x_mot` | `0` | 0/1 | Motion-adaptive intervals |
| `x_mov_pct` | `50` | 10–100 % | Interval scale while moving |
| `x_still_pct` | `300` | 100–1000 % | Interval scale while still |
| `x_still_s` | `60` | 10–3600 s | Quiet time before the device counts as still |
| `x_mgps` | `1` | 0/1 | With motion enabled, run GPS only while moving |
| `x_auto` | `0` | 0/1 | Automatic Portable/Stationary switching (needs `x_mot`) |
| `x_auto_s` | `600` | 60–86400 s | Stillness before probing for saved Wi-Fi |
| `x_wlost_s` | `120` | 30–3600 s | Wi-Fi outage before returning to Portable |
| `x_var` | `0` | 0/1 | Variance-adaptive intervals |
| `x_var_pct` | `25` | 5–100 % | Interval scale after a significant change |
| `x_var_hold` | `120` | 10–3600 s | Time the fast cadence is held |
| `x_pm_d` | `5` | 1–500 µg/m³ | Absolute PM2.5 change counted as significant |
| `x_co2_d` | `50` | 5–2000 ppm | Absolute CO2 change counted as significant |
| `x_rel` | `20` | 1–100 % | Relative change counted as significant |

Adaptive behaviors apply only in Portable and Stationary. Energy Saving keeps its
own interval and fast-path boot unchanged.

## Behavior

### Effective Intervals

For each group the effective interval is:

```text
base     = x_pm_int or x_oth_int, or meas_int when 0
interval = base × motion scale × variance scale
```

Scaled intervals are clamped to at least 3 s (never below the configured base)
and at most one hour. Motion scales both groups. Variance scales each group
independently: PM2.5 drives the PM group and CO2 drives the other group.

### Scheduling

With equal group intervals (the default, and also when only motion scaling is
active), the orchestrator uses the upstream single timer: one combined read
after PM is ready. Different intervals split the timer:

- Each group has its own baseline: `_last_pm_measurement_ms` for PM and
  `_last_measurement_ms` for the other group.
- A due group is requested on its own; PM is requested only when ready. When
  PM is due but still warming up, a due other group waits for it, so reads
  stay combined, unless the other group is overdue by a full extra interval.
- PM sleep, pre-wake, and refresh decisions use the PM deadline, so a long PM
  interval sleeps the SPS30 fan and wakes it one warmup period early.
- A result updates only the groups it read. Other fields keep their latest
  reading, and a failed read leaves that group invalid until its next read.
- Every scheduled result still updates the chart cache, BLE Measures, route
  files, and the cloud snapshot, so records follow the fastest group.

A settings change restarts both baselines, as upstream does for `meas_int`.
Motion and variance changes keep the baselines, so a shorter interval can
trigger a read immediately.

### Offline Logging

In Portable, with no BLE client connected and no user tracking session, each
scheduled measurement is appended to an automatic route session in the stock
route format. The session closes when a phone connects, when the user starts
tracking, on mode change, Clear Data, deep sleep, or shutdown. If the phone
disconnects again within five minutes, the same session is resumed so a flaky
link does not fragment History.

Offline sessions are ordinary route files. The phone sees them in the History
session list after connecting and downloads them with the standard `list`,
`start`, `fill`, `end`, and `delete` operations; Status never reports them as
tracking. Points carry GPS coordinates when GPS is active and invalid
coordinates otherwise.

Offline logging uses the single route handle, so it never runs at the same
time as a user tracking session. Flash wear follows the stock durability
budget (one sync at most every 30 s).

### Motion

The accelerometer worker polls one sample every 200 ms while motion is enabled:

- V1 samples the existing shake-capture configuration (100 Hz, ±4 g,
  high-pass) between shake bursts. Shake-to-refresh is unchanged.
- V2 has no interrupt line. It configures a 25 Hz, ±4 g high-pass mode and
  polls it. Hardware Test still takes over the sensor and restores motion
  polling on exit.

`MotionDetector` counts samples with dynamic acceleration of at least 60 mg in a
25-sample window (5 s). Six active samples mean Moving. Fewer than two for
`x_still_s` mean Still. Anything between keeps the current state and restarts
the quiet timer. Clipped samples count as activity. Gaps longer than 5 s restart
the window. Five consecutive read errors disable motion polling and report
Unknown.

The orchestrator applies the motion scale and, with `x_mgps` on, overrides the
GPS mode: GPS runs while Moving and sleeps while Still. Always Off is never
overridden, and Unknown motion leaves the stock GPS rule in place.

### Variance

A reading is significant when its change from the previous valid reading
exceeds both the absolute threshold (`x_pm_d` or `x_co2_d`) and `x_rel` percent
of the previous value. A significant reading sets that group's scale to
`x_var_pct` for `x_var_hold` seconds and extends the hold on each further
significant reading. After the hold, each stable reading doubles the interval
until it reaches the base again. Invalid readings are ignored.

### Automatic Portable/Stationary

With `x_auto` and `x_mot` enabled, every 5 s the orchestrator checks whether it
should switch:

| From | Condition | Action |
|---|---|---|
| Portable | Still for `x_auto_s`, no phone connected, no tracking session, saved Wi-Fi exists | Briefly power Wi-Fi and scan; if any saved SSID is visible, enter Stationary |
| Stationary | Device starts moving, or Wi-Fi has been lost for `x_wlost_s` after being online | Return to Portable |

A probe that finds nothing is retried at most every five minutes. The probe
scan uses a one-shot callback on `WifiManager`, so an attached BLE provisioning
session keeps its own scan callback; a phone provisioning request cancels a
running probe. The scan has a 15 s timeout.

If an automatic Stationary entry fails before the first connection, the device
returns to Portable instead of opening the provisioning page. A manual
Stationary entry keeps the upstream provisioning fallback. Switching never
happens during setup sessions, OTA, provisioning pauses, manufacturing, or the
Peripheral Test.

## Configuration

The fork extends the BLE Config characteristic without changing anything the
AirGradient app reads:

- `{"op":"set","x_pm_int":300}` sets one adaptive key per write, the same
  single-field rule as stock keys. Integers and booleans are accepted.
  Out-of-range values return `invalid_config_value`.
- A successful write produces the usual Config delta, for example
  `{"type":"config","x_pm_int":300}`. Only clients that write `x_` keys
  receive such deltas.
- `{"op":"cmd","cmd":"x_get"}` returns the settings as paged
  `{"type":"x_config","pg":1,"tpg":3,...}` notifications with six keys each.
- `{"op":"cmd","cmd":"x_status"}` returns
  `{"type":"x_status","mot":"still","pm_ms":...,"oth_ms":...,"pm_var":...,"oth_var":...,"olog":...,"gps":...}`.
- The 18-key Config read snapshot is unchanged.

[`tools/go_adaptive_cli.py`](../tools/go_adaptive_cli.py) wraps these commands:

```sh
pip install bleak cbor2
python products/go/tools/go_adaptive_cli.py get
python products/go/tools/go_adaptive_cli.py set x_pm_int=300 x_mot=1 x_auto=1
python products/go/tools/go_adaptive_cli.py status
```

The device must already be bonded with the computer, as for the
[BLE integration tests](../tests/ble-integration/README.md).

## Compatibility

| Surface | Change |
|---|---|
| Config read snapshot | Unchanged 18 keys |
| Config writes | New `x_` keys and `x_get` / `x_status` commands; stock keys unchanged |
| Measures, Status | Unchanged. Measures may notify more or less often as intervals change |
| History | Unchanged protocol; offline sessions appear as additional sessions |
| Local HTTP API, cloud | Unchanged; adaptive settings are not exposed there |
| NVS | 17 new `x_*` keys; upstream keys untouched |

## Edge Cases

- A phone that never reconnects lets the offline session grow without a size
  cap, like a long user tracking session.
- An automatic Stationary session unlocks the screen through the stock setup
  flow; auto-lock re-locks it afterwards.
- With motion enabled and a tracking session running, GPS sleeps while the
  device is still. Route points then carry the last fix only while GPS is
  active; while asleep they have invalid coordinates.
- Motion thresholds were chosen from typical walking and vehicle vibration
  levels, not field-tuned. Carry modes such as a backpack or bicycle mount may
  need different thresholds.

## Verification

Host tests:

- [`go_adaptive.tests.cpp`](../tests/go_adaptive.tests.cpp) covers settings,
  scaling, variance, GPS gating, mode decisions, and motion classification.
- [`go_orchestrator.tests.cpp`](../tests/go_orchestrator.tests.cpp) (`[adaptive]`)
  covers split scheduling, PM pre-wake, group merging, offline sessions,
  motion-driven GPS, and auto-mode probing.
- [`go_ble.tests.cpp`](../tests/go_ble.tests.cpp) (`[adaptive]`) covers `x_`
  keys, deltas, and commands.
- `wifi_manager.tests.cpp` covers probe scans.

Hardware behavior is not verified by host tests: motion thresholds while
walking, cycling, or driving; V2 motion polling current; real battery-life
gains; probe-scan timing alongside BLE; and phone-app import of offline
sessions all need on-device checks.
