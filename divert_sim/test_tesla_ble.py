#!/usr/bin/env python3
"""Tesla BLE vehicle-data feed tests: charge-state responses feed the
EvseManager vehicle setters, the poll cadence follows the wake state, and a
sleeping car means no refreshed values (same behaviour as the MQTT source on
a gap)."""

from datetime import datetime

from run_simulations import run_scenario

SCENARIO = "data/scenarios/tesla_ble_feed.json"


def _t(row):
    return datetime.fromisoformat(row["time"].replace("Z", "+00:00"))


def _rel(rows, row):
    return (_t(row) - _t(rows[0])).total_seconds()


def _num(row, key):
    return float(row[key])


def _polls_between(rows, start, end):
    return [
        _rel(rows, r)
        for r in rows
        if start <= _rel(rows, r) < end and r["evse-001_ble_poll"] == "1"
    ]


def test_charge_state_feeds_vehicle_setters():
    rows = run_scenario(SCENARIO)

    # First infotainment poll fires at t=15 s (the t=10 s VCSEC wake opens a
    # probe window whose immediate poll feeds all four vehicle values through
    # the EvseManager setters).
    first_feed = next(
        r for r in rows
        if _num(r, "evse-001_vehicle_soc") >= 0
    )
    assert _rel(rows, first_feed) <= 35, "first feed-through should happen on the first awake poll"
    assert _num(first_feed, "evse-001_vehicle_soc") == 60
    assert _num(first_feed, "evse-001_vehicle_range") == 200
    assert _num(first_feed, "evse-001_vehicle_charge_limit") == 80
    assert _num(first_feed, "evse-001_vehicle_eta") == 1800  # 30 min in seconds


def test_cadence_follows_wake_state():
    rows = run_scenario(SCENARIO)

    # Idle + awake: polls at the awake interval (30 s).
    idle_polls = _polls_between(rows, 35, 295)
    gaps = [b - a for a, b in zip(idle_polls, idle_polls[1:])]
    assert idle_polls and all(g == 30 for g in gaps), gaps

    # Asleep (300..700): the car is left alone -- no infotainment polls.
    assert not _polls_between(rows, 305, 695)

    # Charging keeps the car active: fast 10 s cadence. The first poll that
    # returns charging=1 is t=1515; the fast cadence starts at t=1525 (the car
    # idle window before t=900, so until then the sleep cadence applies, and
    # a charge state older than the active-freshness floor cannot count as
    # active), then every poll keeps the state fresh.
    charging_polls = _polls_between(rows, 1550, 1640)
    assert len(charging_polls) >= 7, charging_polls
    gaps = [b - a for a, b in zip(charging_polls, charging_polls[1:])]
    assert all(g == 10 for g in gaps), gaps

    # Asleep again (1800..2700): no polls there either.
    assert not _polls_between(rows, 1810, 2695)


def test_sleeping_car_holds_stale_values():
    rows = run_scenario(SCENARIO)

    # While the car sleeps (300..700), the last known values are neither
    # refreshed nor dropped -- the consumers' staleness model is the MQTT
    # source's: a gap means no refresh, nothing is invalidated.
    held = [
        _num(r, "evse-001_vehicle_soc")
        for r in rows
        if 305 <= _rel(rows, r) < 695
    ]
    assert held and all(v == 60 for v in held), sorted(set(held))

    held = [
        _num(r, "evse-001_vehicle_soc")
        for r in rows
        if 1810 <= _rel(rows, r) < 2695
    ]
    assert held and all(v == 65 for v in held), sorted(set(held))


def test_probe_refreshes_shortly_after_wake():
    rows = run_scenario(SCENARIO)

    # The car wakes at t=700; the next VCSEC report opens a probe window and
    # the fresh values are read within it, before the sleep cadence would
    # have allowed a poll.
    refreshed = next(
        r for r in rows
        if _rel(rows, r) > 700 and _num(r, "evse-001_vehicle_soc") == 65
    )
    assert _rel(rows, refreshed) <= 720, _rel(rows, refreshed)

    # Same after the second sleep: the wake at t=2700 is picked up quickly.
    refreshed = next(
        r for r in rows
        if _rel(rows, r) > 2700 and _num(r, "evse-001_vehicle_soc") == 70
    )
    assert _rel(rows, refreshed) <= 2750, _rel(rows, refreshed)
