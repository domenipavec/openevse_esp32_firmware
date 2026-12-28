# Vehicle

Give the charger your car's state of charge and the [Dashboard](dashboard.md)
turns from a power meter into a *charging* meter: SOC progress, time to full,
and SOC/range-based [session limits](dashboard.md#session-limits).

![Vehicle settings](screenshots/settings-vehicle-dark-desktop.png)

Choose a data source under Settings → Vehicle:

- **Tesla** — sign in with your Tesla account and pick the vehicle; the
  charger reads SOC, range, and charge ETA directly.
- **Tesla (BLE)** — talks to the car over Bluetooth LE, no Tesla account:
  the charger polls the vehicle directly and feeds the same SOC / range /
  charge-limit / ETA data. Built into the large-flash (16 MB / core-3) builds
  only — `vehicle_data_src` selects it (`VEHICLE_DATA_SRC_TESLA_BLE`), and the
  source is configured with `tesla_ble_address` (the car's BLE MAC address),
  `tesla_ble_vin` (optional VIN filter) and the poll cadence
  `tesla_ble_vcsec_poll_interval`, `tesla_ble_poll_interval_awake`,
  `tesla_ble_poll_interval_active` and `tesla_ble_sleep_timeout` (seconds).
  Telemetry polls never wake the car; the cadence backs off once the car is
  idle so it can sleep. Range is reported in rated miles like the Tesla
  account source, so pair it with the `mqtt_vehicle_range_miles` flag.

  **Pairing** (Settings → Vehicle → Tesla (BLE)): the charger generates its
  own private key, persisted locally (`tesla_ble_key_role` selects the role
  requested when the key is sent — CHARGING_MANAGER by default, the
  least-privilege role that still covers charging). Press **Generate key**,
  then **Send key to vehicle**, and confirm the prompt on the car's
  touchscreen within 30 seconds. The car must be connected when the send
  goes out — sit in the car with it awake (the page shows Connecting… until
  the BLE link is up; a send while disconnected fails and can be retried
  once the page stops showing Connecting…). The key is then listed under
  Controls → Locks in the car. If the car later removes the key, pairing is
  required again and the polling pauses until a key is accepted. Progress
  and status (`tesla_ble_pairing_required`, `tesla_ble_pairing_state`,
  `tesla_ble_has_key`) show on the page; the actions are
  `POST /tesla_ble/pair` with `{"action": "generate"}` or `{"action":
  "send"}`. Generating a new key replaces the stored one, so re-pairing is
  needed afterwards.
- **MQTT** — point the SOC / range / ETA / charge-limit topics at any source
  you already have (Home Assistant car integrations, evcc, custom scripts).
- **OCPP** — where the CSMS supplies vehicle data.
- **HTTP** — POST `{"battery_level": <pct>, "battery_range": <km>}` to the
  device's `/status` endpoint.

Range can be reported in miles or kilometres (`mqtt_vehicle_range_miles`).
The home-battery topics (`mqtt_home_battery_soc` / `mqtt_home_battery_power`)
additionally show your house battery on the [Monitoring](monitoring.md) page.
