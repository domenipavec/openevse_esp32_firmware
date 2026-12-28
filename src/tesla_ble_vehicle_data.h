#ifndef _TESLA_BLE_VEHICLE_DATA_H
#define _TESLA_BLE_VEHICLE_DATA_H

#if ENABLE_TESLA_BLE

#include <stdint.h>

#include "evse_man.h"

// Tesla BLE vehicle data feed: maps the Tesla BLE protocol responses onto
// EvseManager's vehicle setters (the same ones the cloud-API tesla_client.cpp
// feeds) and decides when the BLE transport should poll.
//
// Deliberately BLE-free: the TeslaBLE library's nanopb-generated types do not
// compile outside the ESP-IDF builds, so responses arrive as the plain-data
// views below (src/tesla_ble_client.cpp does the mapping) and every decision
// here is driven by a caller-supplied millis() value. That is what lets the
// native simulator (divert_sim) run this logic against a fake car.
//
// Poll policy mirrors the reference ESPHome component (yoziru/
// esphome-tesla-ble, which wraps the same library): telemetry polls always go
// out with NO_WAKE_SKIP so a sleeping car is never woken for data, the cadence
// comes from an InfotainmentPollPolicy (defaults awake 30 s / active 10 s /
// sleep timeout 660 s, same numbers as the ESPHome config), and a VCSEC poll
// runs on its own faster cadence to track the sleep state.
//
// Disconnect handling mirrors the MQTT vehicle source: nothing is invalidated
// on a gap, values simply stop being refreshed. A stale sample is never
// re-fed -- setters fire only from a fresh response that actually carried the
// field.

// Plain-data view of a CarServer_ChargeState response.
struct TeslaBleChargeData
{
  bool has_soc = false;              // battery_level, percent
  int soc = 0;
  bool has_range = false;            // battery_range, rated miles (same unit
  float range = 0;                   // the cloud API source feeds, so the
                                     // mqtt_vehicle_range_miles flag applies)
  bool has_charge_limit = false;     // charge_limit_soc, percent
  int charge_limit = 0;
  bool has_minutes_to_full = false;  // minutes_to_full_charge
  int minutes_to_full = 0;
  bool is_charging = false;          // charging_state reports Charging
};

// Plain-data view of a VCSEC_VehicleStatus response.
struct TeslaBleVehicleStatusData
{
  bool has_sleep_status = false;  // vehicleSleepStatus was present
  bool is_asleep = false;
  bool has_charge_port = false;
  bool charge_port_open = false;
};

// What the BLE transport should do this loop() iteration.
struct TeslaBlePollDecision
{
  bool vcsec_poll = false;         // vcsec_poll(NO_WAKE_SKIP)
  bool infotainment_poll = false;  // infotainment_poll(NO_WAKE_SKIP)
};

class TeslaBleVehicleData
{
  public:
    explicit TeslaBleVehicleData(EvseManager &evse) :
      _evse(&evse)
    {
    }

    // Poll cadence, seconds (ESPHome component defaults).
    void set_poll_intervals(uint32_t vcsec_s, uint32_t awake_s,
                            uint32_t active_s, uint32_t sleep_timeout_s)
    {
      _vcsec_interval_ms = vcsec_s * 1000;
      _awake_interval_ms = awake_s * 1000;
      _active_interval_ms = active_s * 1000;
      _sleep_timeout_ms = sleep_timeout_s * 1000;
    }

    // Called every loop() iteration. Polls fire only on an established link;
    // with commands still queued the whole cycle is skipped (the ESPHome
    // component does the same, so the cadence does not advance while the
    // transport is busy).
    TeslaBlePollDecision poll(uint32_t now_ms, bool link_connected,
                              bool commands_pending = false);

    // Response callbacks. `now_ms` is millis() when the response arrived.
    void on_vehicle_status(const TeslaBleVehicleStatusData &s, uint32_t now_ms);
    void on_charge_state(const TeslaBleChargeData &d, uint32_t now_ms);
    void on_closures_state(bool sentry_mode_active, uint32_t now_ms);

    // Link / pairing state changes.
    void on_link_lost(uint32_t now_ms);
    void on_key_not_paired(uint32_t now_ms);
    // The vehicle confirmed a freshly sent key (whitelist add succeeded);
    // polling can resume after a rejection paused it.
    void on_key_paired() { _key_rejected = false; }

    // /status helpers. awake state: -1 unknown, 0 asleep, 1 awake.
    int awake_state() const
    {
      return _vehicle_status_known ? (_was_asleep ? 0 : 1) : -1;
    }
    uint32_t seconds_since_data(uint32_t now_ms) const
    {
      return 0 == _last_data_ms ? 0 : (now_ms - _last_data_ms) / 1000;
    }
    bool is_key_rejected() const { return _key_rejected; }

  private:
    // Idle-time probing (ESPHome handle_vehicle_status): a car last seen
    // asleep gets a short window at the awake cadence in case it woke on its
    // own, so a plug-in is picked up without waiting out the sleep cadence.
    void begin_probe_window(uint32_t now_ms, uint32_t window_ms)
    {
      _probe_start_ms = now_ms;
      _probe_window_ms = window_ms;
    }
    bool probe_window_active(uint32_t now_ms) const
    {
      return _probe_window_ms != 0 &&
             now_ms - _probe_start_ms < _probe_window_ms;
    }
    // Freshness floors as the ESPHome component sizes them: sleep-state data
    // is trusted against 2x the VCSEC interval, activity against 2x the
    // awake interval (both floored at 120 s).
    uint32_t status_freshness_ms() const
    {
      uint32_t floor_ms = 120000;
      return _vcsec_interval_ms * 2 > floor_ms ? _vcsec_interval_ms * 2
                                               : floor_ms;
    }
    uint32_t active_freshness_ms() const
    {
      uint32_t floor_ms = 120000;
      return _awake_interval_ms * 2 > floor_ms ? _awake_interval_ms * 2
                                               : floor_ms;
    }

    EvseManager *_evse;

    // Cadence (ESPHome config defaults).
    uint32_t _vcsec_interval_ms = 10000;
    uint32_t _awake_interval_ms = 30000;
    uint32_t _active_interval_ms = 10000;
    uint32_t _sleep_timeout_ms = 660000;

    // InfotainmentPollPolicy state (TeslaBLE/polling_policy.h semantics).
    uint32_t _idle_since_ms = 0;
    uint32_t _last_poll_ms = 0;

    // Probe window state.
    uint32_t _probe_start_ms = 0;
    uint32_t _probe_window_ms = 0;
    bool _probe_poll_pending = false;
    bool _probe_started = false;
    uint32_t _last_probe_ms = 0;

    // VCSEC vehicle status.
    uint32_t _last_vcsec_poll_ms = 0;
    bool _vehicle_status_known = false;
    bool _was_asleep = false;
    uint32_t _last_vehicle_status_ms = 0;
    bool _charge_port_known = false;
    bool _charge_port_open = false;

    // Charge state / closures freshness for the active-cadence decision.
    uint32_t _last_charge_ms = 0;
    bool _last_charging = false;
    uint32_t _last_closures_ms = 0;
    bool _last_sentry = false;

    // Pairing + data freshness for /status.
    bool _key_rejected = false;
    uint32_t _last_data_ms = 0;
};

#endif // ENABLE_TESLA_BLE

#endif // _TESLA_BLE_VEHICLE_DATA_H
