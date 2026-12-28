"""Tests for simulation, validation and filtering of sensor data."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from sensors import (BatterySensor, LidarSensor, MedianFilter,   # noqa: E402
                     MotorTemperatureSensor, SensorArray,
                     SensorStatus, VehicleContext)


# ---------------------------------------------------------------------------
# median filter
# ---------------------------------------------------------------------------

def test_median_filter_rejects_a_single_spike() -> None:
    filt = MedianFilter(window=5)
    for value in (2.0, 2.0, 2.0, 2.0):
        filt.push(value)
    assert filt.push(50.0) == pytest.approx(2.0)


def test_median_filter_follows_a_real_change() -> None:
    filt = MedianFilter(window=3)
    filt.push(1.0)
    filt.push(5.0)
    assert filt.push(5.0) == pytest.approx(5.0)


def test_median_filter_window_must_be_odd() -> None:
    with pytest.raises(ValueError):
        MedianFilter(window=4)


# ---------------------------------------------------------------------------
# lidar
# ---------------------------------------------------------------------------

def test_lidar_reports_max_range_on_a_clear_route() -> None:
    lidar = LidarSensor(obstacles=[])
    reading = lidar.read(VehicleContext(tick=0, position_m=0.0))
    assert reading.is_valid
    assert reading.value == pytest.approx(LidarSensor.MAX_RANGE_M, abs=0.2)


def test_lidar_distance_shrinks_as_the_vehicle_approaches() -> None:
    """The median filter needs its window to fill before it tracks a change."""
    lidar = LidarSensor(obstacles=[(20.0, 1.0)])

    for tick in range(5):
        far = lidar.read(VehicleContext(tick=tick, position_m=12.0)).value
    for tick in range(5, 10):
        near = lidar.read(VehicleContext(tick=tick, position_m=18.0)).value

    assert far is not None and near is not None
    assert near < far


def test_lidar_ignores_obstacles_already_behind_the_vehicle() -> None:
    lidar = LidarSensor(obstacles=[(5.0, 1.0)])
    reading = lidar.read(VehicleContext(tick=0, position_m=9.0))
    assert reading.value == pytest.approx(LidarSensor.MAX_RANGE_M, abs=0.2)


# ---------------------------------------------------------------------------
# fault injection and validation
# ---------------------------------------------------------------------------

def test_injected_signal_loss_is_reported_as_invalid() -> None:
    lidar = LidarSensor(obstacles=[])
    lidar.inject(SensorStatus.NO_SIGNAL, start_tick=5, duration=3)

    assert lidar.read(VehicleContext(tick=4)).is_valid
    faulty = lidar.read(VehicleContext(tick=5))
    assert not faulty.is_valid
    assert faulty.status is SensorStatus.NO_SIGNAL
    assert faulty.value is None


def test_sensor_recovers_after_the_fault_window() -> None:
    lidar = LidarSensor(obstacles=[])
    lidar.inject(SensorStatus.NO_SIGNAL, start_tick=2, duration=2)
    lidar.read(VehicleContext(tick=2))
    assert lidar.read(VehicleContext(tick=4)).is_valid


def test_out_of_range_values_are_rejected() -> None:
    lidar = LidarSensor(obstacles=[])
    lidar.inject(SensorStatus.OUT_OF_RANGE, start_tick=0, duration=1)
    reading = lidar.read(VehicleContext(tick=0))
    assert reading.status is SensorStatus.OUT_OF_RANGE
    assert reading.value is None
    assert reading.raw is not None       # the raw sample is kept for diagnostics


def test_a_frozen_signal_is_detected_as_stuck() -> None:
    sensor = MotorTemperatureSensor(ambient_c=40.0)
    sensor.noise = 0.0                   # a perfectly steady simulated value
    sensor.inject(SensorStatus.STUCK, start_tick=0, duration=100)
    ctx = VehicleContext(tick=0, speed_mps=0.0)

    statuses = []
    for tick in range(20):
        ctx.tick = tick
        statuses.append(sensor.read(ctx).status)

    assert SensorStatus.STUCK in statuses


# ---------------------------------------------------------------------------
# battery and temperature models
# ---------------------------------------------------------------------------

def test_battery_drains_with_distance() -> None:
    battery = BatterySensor(initial_pct=80.0, drain_per_m=0.5)

    for tick in range(5):
        start = battery.read(VehicleContext(tick=tick, distance_travelled_m=0.0)).value
    for tick in range(5, 10):
        later = battery.read(VehicleContext(tick=tick, distance_travelled_m=20.0)).value

    assert start is not None and later is not None
    assert later < start


def test_battery_never_reports_a_negative_charge() -> None:
    battery = BatterySensor(initial_pct=5.0, drain_per_m=1.0)
    reading = battery.read(VehicleContext(tick=0, distance_travelled_m=500.0))
    assert reading.value is None or reading.value >= 0.0


def test_motor_heats_up_while_driving() -> None:
    motor = MotorTemperatureSensor(ambient_c=35.0)
    ctx = VehicleContext(tick=0, speed_mps=1.2)
    first = motor.read(ctx).value
    for tick in range(1, 30):
        ctx.tick = tick
        last = motor.read(ctx).value
    assert first is not None and last is not None
    assert last > first


# ---------------------------------------------------------------------------
# sensor array
# ---------------------------------------------------------------------------

def test_array_reads_every_sensor_once_per_cycle() -> None:
    array = SensorArray([
        LidarSensor(obstacles=[]),
        BatterySensor(),
        MotorTemperatureSensor(),
    ])
    readings = array.read_all(VehicleContext(tick=0))
    assert set(readings) == {"lidar_front", "battery_soc", "motor_temp"}
    assert all(r.tick == 0 for r in readings.values())


def test_reading_serialises_for_telemetry() -> None:
    reading = LidarSensor(obstacles=[]).read(VehicleContext(tick=7))
    payload = reading.to_dict()
    assert payload["name"] == "lidar_front"
    assert payload["unit"] == "m"
    assert payload["status"] == "OK"
