#include "tesla_ble_client.h"

#if ENABLE_TESLA_BLE

#include "app_config.h"
#include "debug.h"
#include "input.h"

#include <state_text.h>

#include <algorithm>
#include <cstdio>

// ---------------------------------------------------------------------------
// Library log bridge. The library's default ESP_PLATFORM path writes via
// esp_log, which lands on UART0 -- the RAPI port on this board. Route it to
// the debug stream instead.
// ---------------------------------------------------------------------------

static void tesla_ble_log_cb(TeslaBLE::LogLevel level, const char *tag, int line,
                             const char *format, va_list args)
{
  (void)tag;
  (void)line;

  // Note: do not name TeslaBLE::LogLevel::DEBUG here -- MicroDebug.h defines
  // a DEBUG macro that would rewrite the token. Compare by level value
  // instead (defs.h: 0 ERROR, 1 WARN, 2 INFO, 3 DEBUG, 4 VERBOSE).
#ifndef ENABLE_DEBUG
  if (level >= TeslaBLE::LogLevel(3)) {
    return;
  }
#endif

  char buf[256];
  if (vsnprintf(buf, sizeof(buf), format, args) <= 0) {
    return;
  }
  DEBUG_PORT.printf("[TeslaBLE] %s\n", buf);
}

// ---------------------------------------------------------------------------
// Response mapping. The TeslaBleVehicleData logic is BLE-free so the simulator
// can run it; these helpers translate the library's nanopb-generated types.
// ---------------------------------------------------------------------------

static TeslaBleVehicleStatusData map_vehicle_status(const VCSEC_VehicleStatus &s)
{
  TeslaBleVehicleStatusData d;

  // vehicleSleepStatus is a plain enum (no presence flag); UNDEFINED means
  // the car did not report a state.
  auto asleep = TeslaBLE::state_text::sleep_status((int)s.vehicleSleepStatus);
  d.has_sleep_status = asleep.has_value();
  d.is_asleep = asleep.value_or(false);

  if (s.has_closureStatuses) {
    d.has_charge_port = true;
    d.charge_port_open =
        VCSEC_ClosureState_E_CLOSURESTATE_OPEN == s.closureStatuses.chargePort;
  }
  return d;
}

static TeslaBleChargeData map_charge_state(const CarServer_ChargeState &s)
{
  TeslaBleChargeData d;

  d.is_charging = TeslaBLE::state_text::is_charging(s.charging_state.which_type);

  if (s.which_optional_battery_level == CarServer_ChargeState_battery_level_tag) {
    d.has_soc = true;
    d.soc = s.optional_battery_level.battery_level;
  }
  if (s.which_optional_battery_range == CarServer_ChargeState_battery_range_tag) {
    d.has_range = true;
    d.range = s.optional_battery_range.battery_range;
  }
  if (s.which_optional_charge_limit_soc ==
      CarServer_ChargeState_charge_limit_soc_tag) {
    d.has_charge_limit = true;
    d.charge_limit = s.optional_charge_limit_soc.charge_limit_soc;
  }
  if (s.which_optional_minutes_to_full_charge ==
      CarServer_ChargeState_minutes_to_full_charge_tag) {
    d.has_minutes_to_full = true;
    d.minutes_to_full = s.optional_minutes_to_full_charge.minutes_to_full_charge;
  }
  return d;
}

// ---------------------------------------------------------------------------
// TeslaBleNvsStorage
// ---------------------------------------------------------------------------

TeslaBleNvsStorage::~TeslaBleNvsStorage()
{
  if (handle_) {
    nvs_close(handle_);
    handle_ = 0;
  }
}

bool TeslaBleNvsStorage::begin()
{
  // nvs_flash_init() already ran in the Arduino core startup; opening the
  // namespace is all that is left. A failure degrades to no persistence --
  // the library re-authenticates each connection without saved sessions.
  nvs_handle_t handle;
  if (nvs_open("tesla_ble", NVS_READWRITE, &handle) != ESP_OK) {
    return false;
  }
  handle_ = handle;
  return true;
}

// Only "session_infotainment" (20 chars) exceeds NVS's 15-char key cap; the
// other library keys are used as-is. The shortened name must stay stable
// because NVS data outlives firmware upgrades.
const char *TeslaBleNvsStorage::map_key(const std::string &key) const
{
  if (key == "session_infotainment") {
    return "infotainment";
  }
  return key.c_str();
}

bool TeslaBleNvsStorage::load(const std::string &key, std::vector<uint8_t> &buffer)
{
  if (!handle_) {
    return false;
  }

  size_t size = 0;
  if (nvs_get_blob(handle_, map_key(key), nullptr, &size) != ESP_OK || size == 0) {
    return false;
  }
  buffer.resize(size);
  return nvs_get_blob(handle_, map_key(key), buffer.data(), &size) == ESP_OK;
}

bool TeslaBleNvsStorage::save(const std::string &key, const std::vector<uint8_t> &buffer)
{
  if (!handle_) {
    return false;
  }

  if (nvs_set_blob(handle_, map_key(key), buffer.data(), buffer.size()) != ESP_OK) {
    return false;
  }
  return nvs_commit(handle_) == ESP_OK;
}

bool TeslaBleNvsStorage::remove(const std::string &key)
{
  if (!handle_) {
    return false;
  }

  if (nvs_erase_key(handle_, map_key(key)) != ESP_OK) {
    return false;
  }
  return nvs_commit(handle_) == ESP_OK;
}

// ---------------------------------------------------------------------------
// TeslaBleBleAdapter
// ---------------------------------------------------------------------------

bool TeslaBleBleAdapter::write(const std::vector<uint8_t> &data)
{
  return client_ && client_->write_frame(data);
}

// ---------------------------------------------------------------------------
// TeslaBleClient
// ---------------------------------------------------------------------------

// global instance
TeslaBleClient teslaBleClient;

bool TeslaBleClient::begin(const char *address, const char *vin, uint8_t addr_type)
{
  if (!NimBLEDevice::isInitialized()) {
    NimBLEDevice::init("OpenEVSE");
  }

  TeslaBLE::set_log_callback(tesla_ble_log_cb);

  storage_ = std::make_shared<TeslaBleNvsStorage>();
  if (!storage_->begin()) {
    // Keep going without persistence: sessions then live for one connection.
    DEBUG_PORT.printf("[TeslaBLE] NVS unavailable, continuing without persistence\n");
  }

  ble_adapter_ = std::make_shared<TeslaBleBleAdapter>(this);
  // The Vehicle constructor loads the private key and both domain sessions
  // from the storage adapter, so it must come after it is initialized.
  vehicle_ = std::make_shared<TeslaBLE::Vehicle>(ble_adapter_, storage_);
  vehicle_->set_vin(vin);

  // The feed owns the poll cadence and the EvseManager vehicle setters; the
  // responses only pass through here. Cadence comes from the config via
  // tesla_ble_apply_config().
  vehicle_data_ = std::make_unique<TeslaBleVehicleData>(evse);

  vehicle_->set_vehicle_status_callback([this](const VCSEC_VehicleStatus &s) {
    vehicle_data_->on_vehicle_status(map_vehicle_status(s), millis());
  });
  vehicle_->set_charge_state_callback([this](const CarServer_ChargeState &s) {
    vehicle_data_->on_charge_state(map_charge_state(s), millis());
  });
  vehicle_->set_closures_state_callback([this](const CarServer_ClosuresState &s) {
    const bool sentry = s.has_sentry_mode_state &&
        TeslaBLE::state_text::sentry_mode_active(s.sentry_mode_state.which_type);
    vehicle_data_->on_closures_state(sentry, millis());
  });
  vehicle_->set_key_not_paired_callback([this]() {
    vehicle_data_->on_key_not_paired(millis());
  });

  nimble_client_ = NimBLEDevice::createClient();
  if (!nimble_client_) {
    // Leave the object consistent with the stopped state, or is_running()
    // stays true forever and only the next config change can recover.
    vehicle_data_ = nullptr;
    vehicle_ = nullptr;
    ble_adapter_ = nullptr;
    storage_ = nullptr;
    has_key_flag_ = false;
    return false;
  }
  nimble_client_->setClientCallbacks(this, false);
  peer_address_ = NimBLEAddress(address, addr_type);

  pairing_state_ = PAIRING_STATE_IDLE;
  // Key state after the storage load (loop-task call, like every library
  // entry point -- sampled here rather than read cross-task in /status).
  has_key_flag_ = vehicle_->has_private_key();
  reconnect_at_ = millis();
  return true;
}

void TeslaBleClient::stop()
{
  // Reset our state exactly once, while vehicle_/vehicle_data_ are still
  // valid. NimBLE runs disconnect asynchronously (ble_gap_terminate) and
  // fires onDisconnect from its host task, which can beat us here --
  // connection_lost()'s established_.exchange() makes whichever call runs
  // first mark the reset pending and the other one a no-op. stop() runs the
  // reset synchronously (it is on a loop-side task), then stops the link.
  pair_request_generate_ = false;
  pair_request_send_ = false;
  pairing_state_ = PAIRING_STATE_IDLE;
  has_key_flag_ = false;
  connection_lost();
  link_connected_ = false;
  drain_link_reset();

  if (nimble_client_) {
    nimble_client_->disconnect();
    // deleteClient marks the object self-delete-on-disconnect when it is
    // still connected/disconnecting, so the library frees it on the host
    // task after onDisconnect has run; a re-begin creates a fresh one.
    NimBLEDevice::deleteClient(nimble_client_);
    nimble_client_ = nullptr;
  }

  vehicle_data_ = nullptr;
  vehicle_ = nullptr;
  ble_adapter_ = nullptr;
  storage_ = nullptr;
}

bool TeslaBleClient::write_frame(const std::vector<uint8_t> &data)
{
  // Whole-frame admission: only queue complete frames, so a rejected write
  // never leaves half a frame in flight. A false return surfaces to the
  // library as a failed attempt and it retries the frame. tx_chunks_ is
  // cleared from NimBLE's host task on disconnect, so admission checks and
  // the emplace loop are one critical section.
  const size_t chunks = (data.size() + TX_CHUNK_LENGTH - 1) / TX_CHUNK_LENGTH;
  std::lock_guard<std::mutex> lock(queue_mutex_);
  if (!established_ || tx_chunks_.size() + chunks > TX_MAX_CHUNKS) {
    return false;
  }

  for (size_t i = 0; i < data.size(); i += TX_CHUNK_LENGTH) {
    size_t len = std::min(TX_CHUNK_LENGTH, data.size() - i);
    tx_chunks_.emplace_back(data.begin() + i, data.begin() + i + len);
  }
  return true;
}

void TeslaBleClient::schedule_reconnect()
{
  // May run on NimBLE's host task (onConnectFail/onDisconnect); the loop task
  // reads it via the atomic.
  reconnect_at_.store(millis() + RECONNECT_DELAY_MS, std::memory_order_relaxed);
}

void TeslaBleClient::connection_lost()
{
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    write_char_ = nullptr;
    read_char_ = nullptr;
    tx_chunks_.clear();
    rx_frames_.clear();
  }
  // exchange() makes the stop()-vs-async-onDisconnect race a no-op for the
  // loser: exactly one caller marks the reset pending. The reset itself
  // (library set_connected + on_link_lost) runs on the loop task via
  // drain_link_reset(), never on NimBLE's host task.
  if (established_.exchange(false)) {
    link_reset_pending_ = true;
  }
  schedule_reconnect();
}

// loop task (or stop(), which runs on the task calling it): apply the reset
// a lost link stands for. vehicle_/vehicle_data_ are guaranteed non-null
// while link_reset_pending_ is set: only stop()/begin-failure null them, and
// both drain the flag first.
void TeslaBleClient::drain_link_reset()
{
  if (link_reset_pending_.exchange(false)) {
    // Resets peer sessions and pending requests for the next connection.
    vehicle_->set_connected(false);
    vehicle_data_->on_link_lost(millis());
  }
}

// The pairing role is a config option (Keys_Role value from keys.pb.h); an
// out-of-range stored value falls back to CHARGING_MANAGER instead of sending
// an undefined role to the vehicle. The web config endpoint validates the
// value on write, so this is only a safety net for factory-restored or
// hand-edited configs.
static Keys_Role pairing_role()
{
  switch (tesla_ble_key_role) {
    case Keys_Role_ROLE_NONE:
    case Keys_Role_ROLE_SERVICE:
    case Keys_Role_ROLE_OWNER:
    case Keys_Role_ROLE_DRIVER:
    case Keys_Role_ROLE_FM:
    case Keys_Role_ROLE_VEHICLE_MONITOR:
    case Keys_Role_ROLE_CHARGING_MANAGER:
    case Keys_Role_ROLE_GUEST:
      return static_cast<Keys_Role>(tesla_ble_key_role);
    default:
      return Keys_Role_ROLE_CHARGING_MANAGER;
  }
}

// loop task: run the pairing actions the web server parked. Key generation
// (create + persist via the storage adapter) completes inline; the whitelist
// send is a queued command, so its outcome arrives through the callbacks
// below -- "sending" lasts for the response wait and the user-confirm window
// on the car's touchscreen (the vehicle must confirm within the library's
// pairing timeout; with the link down the enqueue rejects and this ends
// immediately as FAILED, which the user can retry).
//
// While an action is in flight, parked requests are left parked (they run
// once the action finishes), so a request the web server acknowledged with
// 200 is never silently dropped.
void TeslaBleClient::drain_pair_requests()
{
  if (!vehicle_) {
    pair_request_generate_ = false;
    pair_request_send_ = false;
    return;
  }

  // One pairing action at a time: a second request while one is in flight
  // would desynchronise pairing_state_ from the in-flight callbacks. The
  // send itself is a queued command -- it fails fast (enqueue rejects) when
  // the BLE link is down, so "sending" covers the response wait and the
  // on-car confirmation window, not a connect or wake phase.
  if (pairing_busy()) {
    return;
  }

  if (pair_request_generate_.exchange(false)) {
    pairing_state_ = PAIRING_STATE_GENERATING;
    DEBUG_PORT.printf("[TeslaBLE] generating a new vehicle key\n");
    vehicle_->regenerate_key([this](const TeslaBLE::OperationResult &result) {
      // Loop task (library command callback).
      pairing_state_ = result.is_success() ? PAIRING_STATE_IDLE
                                           : PAIRING_STATE_FAILED;
      // Key creation destroys and rebuilds the library key context, so
      // /status reads this sample instead of the context itself.
      has_key_flag_ = vehicle_ && vehicle_->has_private_key();
      DEBUG_PORT.printf("[TeslaBLE] key generation %s\n",
                        result.is_success() ? "done" : "failed");
    });
  } else if (pair_request_send_.exchange(false)) {
    pairing_state_ = PAIRING_STATE_SENDING;
    DEBUG_PORT.printf("[TeslaBLE] sending pairing key to vehicle\n");
    vehicle_->pair(pairing_role(), [this](const TeslaBLE::OperationResult &result) {
      // Loop task (library command callback).
      pairing_state_ = result.is_success() ? PAIRING_STATE_IDLE
                                           : PAIRING_STATE_FAILED;
      // pair() creates the key when none is loaded, so re-sample here too.
      has_key_flag_ = vehicle_ && vehicle_->has_private_key();
      if (result.is_success() && vehicle_data_) {
        // The vehicle accepted the key; clear a rejection so polling
        // resumes (on_charge_state clears it too, but only once data
        // actually flows, which needs the polling that was paused).
        vehicle_data_->on_key_paired();
      }
      DEBUG_PORT.printf("[TeslaBLE] key send %s\n",
                        result.is_success() ? "done" : "failed");
    });
  }
}

// Notify callback (NimBLE host task): park the payload for the loop task.
// The queue is bounded; at capacity the loop task has stalled and the stream
// is unrecoverable, so drop the notification rather than grow without limit.
void TeslaBleClient::enqueue_rx_frame(std::vector<uint8_t> &&frame)
{
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (rx_frames_.size() < RX_MAX_FRAMES) {
      rx_frames_.push_back(std::move(frame));
      return;
    }
  }
  DBUGLN("[TeslaBLE] RX queue overflow, dropping notification");
}

// loop task: replay the buffered notifications into the library. All library
// calls (and the EvseManager setters / event_send they trigger) run here.
void TeslaBleClient::drain_rx_queue()
{
  while (vehicle_) {
    std::vector<uint8_t> frame;
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      if (rx_frames_.empty()) {
        return;
      }
      frame = std::move(rx_frames_.front());
      rx_frames_.pop_front();
    }
    vehicle_->on_rx_data(std::move(frame));
  }
}

void TeslaBleClient::connected_setup()
{
  auto *service = nimble_client_->getService(NimBLEUUID(TESLA_BLE_SERVICE_UUID));
  if (!service) {
    DEBUG_PORT.printf("[TeslaBLE] vehicle service not found, retrying\n");
    nimble_client_->disconnect();
    return;
  }

  // connected_setup() runs on the loop task, but onDisconnect (host task)
  // clears the characteristic pointers under queue_mutex_, so the lookup
  // results go in under the same lock.
  NimBLERemoteCharacteristic *write_char = nullptr;
  NimBLERemoteCharacteristic *read_char = nullptr;
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    write_char = service->getCharacteristic(NimBLEUUID(TESLA_BLE_WRITE_UUID));
    read_char = service->getCharacteristic(NimBLEUUID(TESLA_BLE_READ_UUID));
    if (write_char && read_char) {
      write_char_ = write_char;
      read_char_ = read_char;
    }
  }
  if (!write_char || !read_char) {
    DEBUG_PORT.printf("[TeslaBLE] vehicle characteristics not found, retrying\n");
    nimble_client_->disconnect();
    return;
  }

  // The callback runs on NimBLE's host task; buffering the payload here and
  // letting loop() drain_rx_queue() keeps every library call (and therefore
  // the EvseManager setters and event_send) on the loop task.
  if (!read_char->subscribe(true, [this](NimBLERemoteCharacteristic *, uint8_t *data, size_t length, bool) {
        enqueue_rx_frame(std::vector<uint8_t>(data, data + length));
      })) {
    DEBUG_PORT.printf("[TeslaBLE] notify subscription failed, retrying\n");
    nimble_client_->disconnect();
    return;
  }

  established_ = true;
  vehicle_->set_connected(true);
  DEBUG_PORT.printf("[TeslaBLE] connected to vehicle\n");
}

void TeslaBleClient::drain_tx_queue()
{
  // tx_chunks_ is also cleared from NimBLE's host task (onDisconnect ->
  // connection_lost), so the head chunk and the characteristic pointer are
  // taken under the mutex and the blocking write runs outside it. A failed
  // write stays queued and is retried on the next loop() iteration.
  std::vector<uint8_t> chunk;
  NimBLERemoteCharacteristic *write_char = nullptr;
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (tx_chunks_.empty() || !write_char_) {
      return;
    }
    chunk = std::move(tx_chunks_.front());
    tx_chunks_.pop_front();
    write_char = write_char_;
  }
  // write without response: the Tesla characteristic does not ack writes.
  if (!write_char->writeValue(chunk.data(), chunk.size(), false) && established_) {
    // Put it back at the head, ahead of anything write_frame() queued
    // meanwhile. After a disconnect (established_ false) the queue was
    // cleared; do not resurrect stale chunks into the next connection.
    std::lock_guard<std::mutex> lock(queue_mutex_);
    tx_chunks_.push_front(std::move(chunk));
  }
}

void TeslaBleClient::run_polls(uint32_t now_ms)
{
  if (!vehicle_ || !vehicle_data_) {
    return;
  }

  // The feed decides when a poll is due; it also skips its cadence while
  // commands are queued, so the decision is asked with that state.
  TeslaBlePollDecision decision =
      vehicle_data_->poll(now_ms, established_,
                          vehicle_->pending_command_count() > 0);

  // Telemetry never wakes the car: both poll kinds go out NO_WAKE_SKIP. The
  // ESPHome reference component uses NO_WAKE_SKIP for the asleep state and
  // WAKE_IF_NEEDED otherwise; we pin both kinds to NO_WAKE_SKIP so a
  // configured cadence can never wake an infotainment-asleep car from the
  // data source alone (a deliberate deviation, this firmware is a wallbox,
  // not the car's companion app).
  if (decision.vcsec_poll) {
    vehicle_->vcsec_poll(TeslaBLE::WakePolicy::NO_WAKE_SKIP);
  }
  if (decision.infotainment_poll) {
    DBUGLN("[TeslaBLE] polling vehicle data");
    vehicle_->infotainment_poll(TeslaBLE::WakePolicy::NO_WAKE_SKIP);
  }
}

void TeslaBleClient::loop()
{
  if (!vehicle_) {
    // Not running (source not selected / not configured).
    return;
  }

  if (!nimble_client_) {
    // begin() failed to create the GATT client; nothing can recover it here.
    return;
  }

  // Apply a link reset the host task marked pending before anything else
  // touches the library or the feed.
  drain_link_reset();

  // Then the pairing actions parked by the web server. The library rejects a
  // command sent while the link is down, so a send during a disconnect window
  // fails fast and shows as failed in the UI -- the user presses send again
  // once the car is connected.
  drain_pair_requests();

  if (!link_connected_) {
    if ((long)(millis() - reconnect_at_.load(std::memory_order_relaxed)) >= 0) {
      reconnect_at_.store(millis() + RECONNECT_DELAY_MS, std::memory_order_relaxed);
      // deleteAttributes clears the stale service/characteristic objects from
      // the previous connection.
      nimble_client_->connect(peer_address_, true, true, true);
    }
    vehicle_->loop();
    return;
  }

  if (!established_) {
    connected_setup();
    if (!established_) {
      vehicle_->loop();
      return;
    }
  }

  // Notifications buffered by the host task are replayed here, so the
  // library and everything downstream of it runs on the loop task.
  drain_rx_queue();
  drain_tx_queue();
  vehicle_->loop();
  run_polls(millis());
}

void TeslaBleClient::onConnect(NimBLEClient *client)
{
  (void)client;
  link_connected_ = true;
}

void TeslaBleClient::onConnectFail(NimBLEClient *client, int reason)
{
  (void)client;
  DEBUG_PORT.printf("[TeslaBLE] connect failed, reason %d\n", reason);
  link_connected_ = false;
  schedule_reconnect();
}

void TeslaBleClient::onDisconnect(NimBLEClient *client, int reason)
{
  (void)client;
  DEBUG_PORT.printf("[TeslaBLE] disconnected, reason %d\n", reason);
  link_connected_ = false;
  connection_lost();
}

// ---------------------------------------------------------------------------
// App wiring: source selection + config changes.
// ---------------------------------------------------------------------------

// Applies the current config to the running state. Idempotent: it only starts,
// stops or re-configures the client when the wanted state differs from the
// running one. A cadence change applies live; a vehicle address or VIN change
// needs a fresh Vehicle + GATT client, so it restarts the source.
static void tesla_ble_apply_config()
{
  // What the client is currently running against; empty when stopped.
  static String active_address;
  static String active_vin;

  const bool wanted = VEHICLE_DATA_SRC_TESLA_BLE == vehicle_data_src &&
                      tesla_ble_address.length() > 0;

  if (!wanted) {
    if (teslaBleClient.is_running()) {
      DEBUG_PORT.printf("[TeslaBLE] vehicle data source deselected, stopping\n");
      teslaBleClient.stop();
    }
    active_address = "";
    active_vin = "";
    return;
  }

  if (teslaBleClient.is_running()) {
    if (active_address == tesla_ble_address && active_vin == tesla_ble_vin) {
      teslaBleClient.set_poll_intervals(tesla_ble_vcsec_poll_interval,
                                        tesla_ble_poll_interval_awake,
                                        tesla_ble_poll_interval_active,
                                        tesla_ble_sleep_timeout);
      return;
    }
    DEBUG_PORT.printf("[TeslaBLE] vehicle config changed, restarting\n");
    teslaBleClient.stop();
    active_address = "";
    active_vin = "";
  }

  if (teslaBleClient.begin(tesla_ble_address.c_str(), tesla_ble_vin.c_str())) {
    teslaBleClient.set_poll_intervals(tesla_ble_vcsec_poll_interval,
                                      tesla_ble_poll_interval_awake,
                                      tesla_ble_poll_interval_active,
                                      tesla_ble_sleep_timeout);
    active_address = tesla_ble_address;
    active_vin = tesla_ble_vin;
    DEBUG_PORT.printf("[TeslaBLE] vehicle data source started (%s)\n",
                      tesla_ble_address.c_str());
  } else {
    DEBUG_PORT.printf("[TeslaBLE] failed to start vehicle data source\n");
  }
}

// set by tesla_ble_setup(): the config_changed() hook fires during the boot
// config load, long before the app is up, so runtime notifications must not
// start BLE that early. The boot-time start happens in tesla_ble_setup().
static bool tesla_ble_app_ready = false;

void tesla_ble_setup()
{
  tesla_ble_app_ready = true;
  tesla_ble_apply_config();
}

void tesla_ble_notify_config_changed()
{
  if (tesla_ble_app_ready) {
    tesla_ble_apply_config();
  }
}

#endif // ENABLE_TESLA_BLE
