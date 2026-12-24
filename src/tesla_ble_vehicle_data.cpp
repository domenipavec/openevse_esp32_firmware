#include "tesla_ble_vehicle_data.h"

#if ENABLE_TESLA_BLE

#include <Arduino.h>
#include <ArduinoJson.h>

#include "debug.h"
#include "event.h"

TeslaBlePollDecision
TeslaBleVehicleData::poll(uint32_t now_ms, bool link_connected, bool commands_pending)
{
  TeslaBlePollDecision decision;
  if(!link_connected || commands_pending || _key_rejected) {
    return decision;
  }

  // VCSEC poll: tracks the sleep state (and the charge port closure).
  if(now_ms - _last_vcsec_poll_ms >= _vcsec_interval_ms) {
    decision.vcsec_poll = true;
    _last_vcsec_poll_ms = now_ms;
  }

  // Infotainment poll cadence. Mirrors the ESPHome component's update():
  // telemetry polls always go out with NO_WAKE_SKIP; the decision below only
  // picks the interval. Active charging or sentry mode keep the car awake, so
  // they get the fast interval; otherwise the car is idle and after
  // _sleep_timeout_ms of idle time the poll backs off so the car can sleep.
  const bool is_asleep = !_vehicle_status_known || _was_asleep ||
      (now_ms - _last_vehicle_status_ms > status_freshness_ms());
  if(is_asleep) {
    begin_probe_window(now_ms, 0);
    _probe_poll_pending = false;
  }

  const bool active_fresh = _last_charge_ms != 0 &&
      now_ms - _last_charge_ms <= active_freshness_ms();
  const bool charging = !is_asleep && active_fresh && _last_charging;
  const bool sentry = !is_asleep && _last_closures_ms != 0 &&
      now_ms - _last_closures_ms <= active_freshness_ms() && _last_sentry;

  // Freshness floors as the ESPHome component sizes them: sleep-state data
  // is trusted against 2x the VCSEC interval, activity against 2x the awake
  // interval (both floored at 120 s).
  const bool active = charging || sentry;
  // InfotainmentPollPolicy::update() (TeslaBLE/polling_policy.h).
  if(active || 0 == _idle_since_ms) {
    _idle_since_ms = now_ms;
  }
  const bool effective_asleep =
      is_asleep || (!active && now_ms - _idle_since_ms >= _sleep_timeout_ms);

  uint32_t interval_ms = _awake_interval_ms;
  if(effective_asleep) {
    interval_ms = _sleep_timeout_ms;
  } else if(active) {
    interval_ms = _active_interval_ms;
  }
  if(!is_asleep && probe_window_active(now_ms) && interval_ms > _awake_interval_ms) {
    interval_ms = _awake_interval_ms;
  }

  if(!is_asleep &&
     (_probe_poll_pending || now_ms - _last_poll_ms >= interval_ms)) {
    decision.infotainment_poll = true;
    _last_poll_ms = now_ms;
    _probe_poll_pending = false;
  }

  return decision;
}

void
TeslaBleVehicleData::on_vehicle_status(const TeslaBleVehicleStatusData &s, uint32_t now_ms)
{
  // Mirrors the ESPHome component's handle_vehicle_status(). `fresh` compares
  // against the previous status arrival; the idle window is only restarted
  // when the charge port opens on a car we already had fresh data for, so a
  // plug-in is polled at the awake cadence instead of the sleep cadence.
  const bool fresh = _vehicle_status_known &&
      now_ms - _last_vehicle_status_ms <= status_freshness_ms();

  const bool asleep = !s.has_sleep_status || s.is_asleep;
  if(asleep) {
    begin_probe_window(now_ms, 0);
    _probe_poll_pending = false;
  } else if((!fresh || _was_asleep) &&
            (!_probe_started || now_ms - _last_probe_ms >= _sleep_timeout_ms)) {
    begin_probe_window(now_ms, 180000);
    _probe_poll_pending = true;
    _probe_started = true;
    _last_probe_ms = now_ms;
  }

  if(fresh && _charge_port_known && s.has_charge_port && s.charge_port_open &&
     !_charge_port_open && !asleep) {
    // Genuine activity: forget idle timing, next poll starts a fresh window.
    _idle_since_ms = 0;
  }
  if(s.has_charge_port) {
    _charge_port_known = true;
    _charge_port_open = s.charge_port_open;
  }

  _was_asleep = asleep;
  if(s.has_sleep_status) {
    _vehicle_status_known = true;
  }
  _last_vehicle_status_ms = now_ms;
}

void
TeslaBleVehicleData::on_charge_state(const TeslaBleChargeData &d, uint32_t now_ms)
{
  _last_charge_ms = now_ms;
  _last_charging = d.is_charging;
  _key_rejected = false;  // real data means the vehicle accepted our key
  _last_data_ms = now_ms;

  // Only fields the response actually carried are fed -- no re-feeding of
  // stale values (the MQTT source behaves the same on a gap).
  if(d.has_soc) {
    _evse->setVehicleStateOfCharge(d.soc);
  }
  if(d.has_range) {
    _evse->setVehicleRange((int)(d.range + 0.5f));
  }
  if(d.has_charge_limit) {
    _evse->setVehicleChargeLimit(d.charge_limit);
  }
  if(d.has_minutes_to_full) {
    // ETA is kept in seconds, like the cloud API source's time_to_full_charge.
    _evse->setVehicleEta(d.minutes_to_full * 60);
  }

  JsonDocument data;
  if(d.has_soc) {
    data["battery_level"] = d.soc;
  }
  if(d.has_range) {
    data["battery_range"] = d.range;
  }
  if(d.has_charge_limit) {
    data["charge_limit_soc"] = d.charge_limit;
  }
  if(d.has_minutes_to_full) {
    data["time_to_full_charge"] = d.minutes_to_full * 60;
  }
  if(!data.isNull()) {
    event_send(data);
  }
}

void
TeslaBleVehicleData::on_closures_state(bool sentry_mode_active, uint32_t now_ms)
{
  _last_closures_ms = now_ms;
  _last_sentry = sentry_mode_active;
}

void
TeslaBleVehicleData::on_link_lost(uint32_t now_ms)
{
  DBUGLN("[TeslaBLE] vehicle data: link lost");

  // Same reset as the ESPHome component's handle_connection_lost(): forget
  // the sleep state so the first polls after a reconnect re-establish it.
  // Published values are left as they are -- the consumers' staleness model
  // is the MQTT source's: a gap means no refresh, nothing is invalidated.
  _last_vcsec_poll_ms = 0;
  _vehicle_status_known = false;
  _charge_port_known = false;
  begin_probe_window(now_ms, 0);
  _probe_poll_pending = false;
  _last_charge_ms = 0;
  _last_closures_ms = 0;
}

void
TeslaBleVehicleData::on_key_not_paired(uint32_t now_ms)
{
  (void)now_ms;
  if(!_key_rejected) {
    _key_rejected = true;
    DBUGLN("[TeslaBLE] key not paired to vehicle, polling paused");
  }
}

#endif // ENABLE_TESLA_BLE
