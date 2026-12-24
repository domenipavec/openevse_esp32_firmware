#ifndef _TESLA_BLE_CLIENT_H
#define _TESLA_BLE_CLIENT_H

#if ENABLE_TESLA_BLE

#include <Arduino.h>
#include <NimBLEDevice.h>

#include <adapters.h>
#include <nvs.h>
#include <vehicle.h>

#include <atomic>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "tesla_ble_vehicle_data.h"

// Tesla BLE vehicle data source -- library host + app wiring (plan slices 1+2).
//
// Host adapter for the yoziru/tesla-ble library: TeslaBLE::Vehicle drives the
// Tesla BLE protocol and needs the host to provide a BleAdapter (frame
// writes), a StorageAdapter (persisted private key / sessions, NVS here) and
// the BLE plumbing around it: connect, feed on_rx_data() with notifications,
// feed set_connected() with the link state, and call loop().
//
// TeslaBleClient wires that contract over NimBLE-Arduino and owns the GATT
// client lifecycle (async connect, service discovery, notification
// subscription, bounded TX chunk queue, reconnect). Responses are mapped onto
// the plain-data views of TeslaBleVehicleData, which owns the poll cadence
// and feeds the EvseManager vehicle setters. Data-source selection
// (vehicle_data_src) and the BLE config live in app_config; config changes
// reach this module through tesla_ble_notify_config_changed().
//
// Card 3 adds the pairing web UI: the charger generates its own key
// ("generate key"), the user then sends it to the vehicle ("send key") and
// confirms on the car's touchscreen; the config UI for these options lives
// in the same slice.

// GATT interface the Tesla vehicle exposes (service + RX/TX characteristics).
#define TESLA_BLE_SERVICE_UUID "00000211-b2d1-43f0-9b88-960cebf8b91e"
#define TESLA_BLE_WRITE_UUID "00000212-b2d1-43f0-9b88-960cebf8b91e"
#define TESLA_BLE_READ_UUID "00000213-b2d1-43f0-9b88-960cebf8b91e"

// Persistence layer for the TeslaBLE library: blob storage in the "tesla_ble"
// NVS namespace, which already scopes our keys -- the only indirection is
// renaming the one library key longer than NVS's 15-char key cap
// ("session_infotainment", 20 chars).
class TeslaBleNvsStorage : public TeslaBLE::StorageAdapter
{
  public:
    ~TeslaBleNvsStorage();

    bool begin();

    bool load(const std::string &key, std::vector<uint8_t> &buffer) override;
    bool save(const std::string &key, const std::vector<uint8_t> &buffer) override;
    bool remove(const std::string &key) override;

  private:
    const char *map_key(const std::string &key) const;

    nvs_handle_t handle_ = 0;
};

// Frame transport for the TeslaBLE library: hands whole frames over to
// TeslaBleClient::write_frame() for chunking onto the GATT write
// characteristic.
class TeslaBleBleAdapter : public TeslaBLE::BleAdapter
{
  public:
    explicit TeslaBleBleAdapter(class TeslaBleClient *client) : client_(client) {}

    bool write(const std::vector<uint8_t> &data) override;

  private:
    class TeslaBleClient *client_;
};

class TeslaBleClient : public NimBLEClientCallbacks
{
  public:
    TeslaBleClient() = default;

    // Initialises NimBLE, storage and the Vehicle (which loads the persisted
    // key/sessions), then starts an async connect to the vehicle. Call from
    // setup(); pump loop() from the main loop afterwards.
    //
    // `address` is the vehicle's MAC; `addr_type` 0 = public, 1 = random
    // (Tesla vehicles use random addresses -- the discovery step that finds
    // the MAC knows the type).
    bool begin(const char *address, const char *vin, uint8_t addr_type = 1);

    // Releases the GATT client and stops polling. Called when the source is
    // deselected or the vehicle address changes.
    void stop();

    // Pumps one TX chunk, the connection state machine, the library state
    // machine and the vehicle-data poll cycle. Call every loop() iteration.
    void loop();

    bool is_running() const { return vehicle_ != nullptr; }
    bool is_connected() const { return established_; }

    // Pairing (card 3). The web server calls these from its own task, so they
    // only park the request in an atomic -- the library calls themselves run
    // on the loop task in drain_pair_requests(), like every other library
    // entry point. A request parked while another action is in flight stays
    // parked and runs when that action finishes; one parked while the source
    // is not running is discarded (the web server already checks is_running,
    // so this is only a race catch-up).
    void request_generate_key() { pair_request_generate_ = true; }
    void request_send_key() { pair_request_send_ = true; }

    // Pairing state, one of the PAIRING_STATE_* values below. Pairing itself
    // (private key create + persist, whitelist send) is asynchronous; the
    // state changes from the command callbacks on the loop task. FAILED is a
    // result, not a busy marker: a follow-up request replaces it.
    static constexpr int PAIRING_STATE_IDLE = 0;
    static constexpr int PAIRING_STATE_GENERATING = 1;
    static constexpr int PAIRING_STATE_SENDING = 2;
    static constexpr int PAIRING_STATE_FAILED = 3;
    int pairing_state() const { return pairing_state_; }

    // Whether a pairing action is in flight (the web server answers 409 for
    // these; FAILED and IDLE both accept a new request).
    bool pairing_busy() const
    {
      int state = pairing_state_;
      return state == PAIRING_STATE_GENERATING || state == PAIRING_STATE_SENDING;
    }

    // Whether a private key is loaded (created locally and persisted via the
    // storage adapter). Key presence does not prove the vehicle has
    // whitelisted it -- that is what pairing_required reports. Sampled on the
    // loop task into an atomic: has_private_key() dereferences library crypto
    // state that key creation mutates, so it must never be read cross-task.
    bool has_key() const { return has_key_flag_; }

    // True when the vehicle has no usable key for us: none stored yet, or one
    // it has rejected. Drives tesla_ble_pairing_required in /status.
    bool is_pairing_required() const
    {
      return !has_key() || is_key_rejected();
    }

    // Poll cadence (seconds), forwarded to TeslaBleVehicleData. Clamped so a
    // bad config value cannot make the cadence fire every loop() iteration or
    // overflow the s*1000 conversion.
    void set_poll_intervals(uint32_t vcsec_s, uint32_t awake_s, uint32_t active_s,
                            uint32_t sleep_timeout_s)
    {
      if (vehicle_data_) {
        vehicle_data_->set_poll_intervals(clamp_interval_s(vcsec_s),
                                          clamp_interval_s(awake_s),
                                          clamp_interval_s(active_s),
                                          clamp_interval_s(sleep_timeout_s));
      }
    }

    // /status helpers, backed by TeslaBleVehicleData. awake_state() reports
    // what the vehicle last said about its sleep state (or the no-status
    // fallback), not a live measurement.
    int awake_state() const { return vehicle_data_ ? vehicle_data_->awake_state() : -1; }
    uint32_t seconds_since_data(uint32_t now_ms) const
    {
      return vehicle_data_ ? vehicle_data_->seconds_since_data(now_ms) : 0;
    }
    bool is_key_rejected() const
    {
      return vehicle_data_ && vehicle_data_->is_key_rejected();
    }

  private:
    friend class TeslaBleBleAdapter;

    bool write_frame(const std::vector<uint8_t> &data);
    void connected_setup();
    void connection_lost();
    void drain_link_reset();
    void drain_pair_requests();
    void schedule_reconnect();
    void enqueue_rx_frame(std::vector<uint8_t> &&frame);
    void drain_rx_queue();
    void drain_tx_queue();
    void run_polls(uint32_t now_ms);

    static uint32_t clamp_interval_s(uint32_t s)
    {
      return s < 1 ? 1 : (s > 65535 ? 65535 : s);
    }

    // NimBLEClientCallbacks
    void onConnect(NimBLEClient *client) override;
    void onConnectFail(NimBLEClient *client, int reason) override;
    void onDisconnect(NimBLEClient *client, int reason) override;

    // A maximum-size protocol frame (2048 B payload + framing) is ~114 chunks
    // of this size, so the backlog holds a couple of frames; the backlog
    // is bounded so a sick link cannot accumulate frames without limit (the
    // ESPHome component uses the same numbers).
    static constexpr size_t TX_CHUNK_LENGTH = 18;
    static constexpr size_t TX_MAX_CHUNKS = 256;
    // Bound on queued notifications; one loop() iteration drains them, so this
    // only fills if the loop task stalls. Dropping a notification is a stream
    // desync, but at that point the link is unrecoverable anyway.
    static constexpr size_t RX_MAX_FRAMES = 16;
    static constexpr uint32_t RECONNECT_DELAY_MS = 5000;

    std::shared_ptr<TeslaBleNvsStorage> storage_;
    std::shared_ptr<TeslaBleBleAdapter> ble_adapter_;
    std::shared_ptr<TeslaBLE::Vehicle> vehicle_;
    std::unique_ptr<TeslaBleVehicleData> vehicle_data_;

    NimBLEClient *nimble_client_ = nullptr;
    NimBLERemoteCharacteristic *write_char_ = nullptr;
    NimBLERemoteCharacteristic *read_char_ = nullptr;

    // NimBLE fires the notify callbacks and onConnect/onDisconnect from its
    // host task, so everything they touch is atomics, mutex-guarded, or
    // drained onto the loop task (rx_frames_, link_reset_pending_). All
    // library calls (on_rx_data, loop, polls, write_frame, set_connected)
    // happen on the loop task only.
    std::mutex queue_mutex_;
    std::deque<std::vector<uint8_t>> rx_frames_;
    std::deque<std::vector<uint8_t>> tx_chunks_;

    NimBLEAddress peer_address_;
    std::atomic<bool> link_connected_ = false;
    std::atomic<bool> established_ = false;
    // Set by the host-task disconnect path; loop() (or stop()) runs the
    // vehicle reset it stands for, so the library never sees a host-task call.
    std::atomic<bool> link_reset_pending_ = false;
    std::atomic<uint32_t> reconnect_at_ = 0;

    // Pairing requests parked by the web server task, drained on the loop
    // task; pairing_state_ is written by the command callbacks (loop task)
    // and read by /status (web server task).
    std::atomic<bool> pair_request_generate_ = false;
    std::atomic<bool> pair_request_send_ = false;
    std::atomic<int> pairing_state_ = PAIRING_STATE_IDLE;

    // Loop-task sample of the library key state (see has_key()).
    std::atomic<bool> has_key_flag_ = false;
};

// Global instance
extern TeslaBleClient teslaBleClient;

// Boot-time bring-up: starts the source when vehicle_data_src selects it and
// an address is configured. Call from setup().
void tesla_ble_setup();

// config_changed() hook: (re)configures the source when any tesla_ble_* option
// or vehicle_data_src changes at runtime. No-op before tesla_ble_setup() so
// the boot-time config load cannot start BLE before the app is up.
void tesla_ble_notify_config_changed();

#endif // ENABLE_TESLA_BLE

#endif // _TESLA_BLE_CLIENT_H
