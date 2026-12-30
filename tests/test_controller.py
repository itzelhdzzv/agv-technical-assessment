"""State machine and safety tests, driven by synthetic readings."""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Dict, Optional

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from controller import (AGVController, Mission, Route, SafetyLimits,
                        VehicleState, Waypoint)
from sensors import SensorReading, SensorStatus


ROUTE = Route("test-route", [Waypoint("START", 0.0), Waypoint("END", 10.0)])
MISSION = Mission("M-TEST-1", "Test pallet", "START", "END", ROUTE)


def reading(name: str, value: Optional[float], unit: str = "m",
            status: SensorStatus = SensorStatus.OK, tick: int = 0) -> SensorReading:
    return SensorReading(name, value, unit, value, status, tick)


def sensors(lidar: float = 10.0, battery: float = 90.0, temp: float = 40.0,
            lidar_status: SensorStatus = SensorStatus.OK,
            tick: int = 0) -> Dict[str, SensorReading]:
    lidar_value = lidar if lidar_status is SensorStatus.OK else None
    return {
        "lidar_front": reading("lidar_front", lidar_value, "m", lidar_status, tick),
        "battery_soc": reading("battery_soc", battery, "%", tick=tick),
        "motor_temp": reading("motor_temp", temp, "C", tick=tick),
    }


def drive(controller: AGVController, ticks: int, **frame) -> None:
    for tick in range(ticks):
        controller.step(tick, sensors(tick=tick, **frame))


@pytest.fixture
def controller() -> AGVController:
    return AGVController(limits=SafetyLimits(), dt_s=0.1)


def test_starts_idle(controller: AGVController) -> None:
    assert controller.state is VehicleState.IDLE
    assert controller.mission is None


def test_accepting_a_mission_starts_navigation(controller: AGVController) -> None:
    assert controller.accept_mission(MISSION) is True
    assert controller.state is VehicleState.NAVIGATING
    assert controller.mission is MISSION


def test_second_mission_is_refused_while_busy(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    other = Mission("M-TEST-2", "Another pallet", "START", "END", ROUTE)
    assert controller.accept_mission(other) is False
    assert controller.mission is MISSION


def test_idle_vehicle_does_not_move(controller: AGVController) -> None:
    drive(controller, 20)
    assert controller.position_m == 0.0
    assert controller.speed_mps == 0.0


def test_vehicle_advances_along_the_route(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    drive(controller, 10)
    assert controller.position_m == pytest.approx(1.2, abs=1e-6)


def test_mission_completes_and_vehicle_stops(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    drive(controller, 200)
    assert controller.state is VehicleState.ARRIVED
    assert controller.position_m == pytest.approx(ROUTE.length_m)
    assert controller.speed_mps == 0.0


def test_position_never_exceeds_route_length(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    drive(controller, 400)
    assert controller.position_m <= ROUTE.length_m


def test_slows_down_for_a_distant_obstacle(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    controller.step(0, sensors(lidar=2.5))
    assert controller.state is VehicleState.SLOWING
    assert controller.speed_mps == pytest.approx(SafetyLimits().slow_speed_mps)


def test_stops_for_a_close_obstacle(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    controller.step(0, sensors(lidar=1.0))
    assert controller.state is VehicleState.OBSTACLE_STOP
    assert controller.speed_mps == 0.0


def test_stopped_vehicle_holds_its_position(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    drive(controller, 30, lidar=1.0)
    assert controller.position_m == 0.0


def test_resumes_when_the_path_clears(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    drive(controller, 10, lidar=1.0)
    assert controller.state is VehicleState.OBSTACLE_STOP

    controller.step(10, sensors(lidar=9.0))
    assert controller.state is VehicleState.NAVIGATING
    assert controller.speed_mps > 0


def test_obstacle_thresholds_are_ordered() -> None:
    limits = SafetyLimits()
    assert limits.emergency_distance_m < limits.stop_distance_m < limits.slow_distance_m


def test_emergency_stop_on_imminent_collision(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    controller.step(0, sensors(lidar=0.3))
    assert controller.state is VehicleState.EMERGENCY_STOP
    assert controller.speed_mps == 0.0
    assert "Obstacle" in (controller.fault_reason or "")


def test_emergency_stop_on_critical_battery(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    controller.step(0, sensors(battery=8.0))
    assert controller.state is VehicleState.EMERGENCY_STOP
    assert "Battery" in (controller.fault_reason or "")


def test_battery_stops_the_vehicle_at_20_percent(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    controller.step(0, sensors(battery=21.0))
    assert controller.state is VehicleState.NAVIGATING
    controller.step(1, sensors(battery=20.0))
    assert controller.state is VehicleState.EMERGENCY_STOP


def test_emergency_stop_on_motor_overtemperature(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    controller.step(0, sensors(temp=95.0))
    assert controller.state is VehicleState.EMERGENCY_STOP
    assert "temperature" in (controller.fault_reason or "")


def test_single_invalid_reading_is_tolerated(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    controller.step(0, sensors(lidar_status=SensorStatus.NO_SIGNAL))
    assert controller.state is not VehicleState.EMERGENCY_STOP


def test_slows_down_from_the_first_failed_lidar_reading(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    controller.step(0, sensors())
    assert controller.speed_mps == SafetyLimits().cruise_speed_mps

    controller.step(1, sensors(lidar_status=SensorStatus.NO_SIGNAL))
    assert controller.state is VehicleState.SLOWING
    assert controller.speed_mps == SafetyLimits().slow_speed_mps


def test_stopped_vehicle_does_not_move_on_a_failed_lidar_reading(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    controller.step(0, sensors(lidar=1.0))
    assert controller.state is VehicleState.OBSTACLE_STOP

    controller.step(1, sensors(lidar_status=SensorStatus.NO_SIGNAL))
    assert controller.state is VehicleState.OBSTACLE_STOP
    assert controller.speed_mps == 0.0


def test_sustained_invalid_readings_trigger_the_safe_state(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    drive(controller, SafetyLimits().max_invalid_ticks,
          lidar_status=SensorStatus.NO_SIGNAL)
    assert controller.state is VehicleState.EMERGENCY_STOP
    assert "invalid" in (controller.fault_reason or "")


def test_invalid_streak_resets_after_a_good_reading(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    for tick in range(SafetyLimits().max_invalid_ticks - 1):
        controller.step(tick, sensors(lidar_status=SensorStatus.NO_SIGNAL, tick=tick))
    controller.step(99, sensors())
    for tick in range(SafetyLimits().max_invalid_ticks - 1):
        controller.step(100 + tick, sensors(lidar_status=SensorStatus.NO_SIGNAL))
    assert controller.state is not VehicleState.EMERGENCY_STOP


def test_safe_state_is_latched(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    controller.step(0, sensors(lidar=0.3))
    assert controller.state is VehicleState.EMERGENCY_STOP

    drive(controller, 50)
    assert controller.state is VehicleState.EMERGENCY_STOP
    assert controller.speed_mps == 0.0


def test_reset_requires_an_operator_and_returns_to_idle(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    controller.step(0, sensors(lidar=0.3))
    controller.reset()
    assert controller.state is VehicleState.IDLE
    assert controller.fault_reason is None
    assert controller.mission is None


def test_reset_does_nothing_when_not_in_the_safe_state(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    controller.reset()
    assert controller.state is VehicleState.NAVIGATING


def test_vehicle_accepts_work_again_after_a_reset(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    controller.step(0, sensors(lidar=0.3))
    controller.reset()
    assert controller.accept_mission(MISSION) is True
    assert controller.state is VehicleState.NAVIGATING


def test_status_reports_position_and_next_waypoint(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    status = controller.step(0, sensors())
    assert status["state"] == VehicleState.NAVIGATING.value
    assert status["mission_id"] == "M-TEST-1"
    assert status["next_waypoint"] == "END"
    assert 0.0 <= float(status["progress_pct"]) <= 100.0


def test_safe_state_is_reported_with_its_reason(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    status = controller.step(0, sensors(temp=95.0))
    assert status["state"] == VehicleState.EMERGENCY_STOP.value
    assert status["fault_reason"]


def test_events_are_drained_once(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    first = controller.drain_events()
    assert any(event.code == "MISSION_ACCEPTED" for event in first)
    assert controller.drain_events() == []


def test_progress_is_zero_at_the_start_and_full_on_arrival(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    assert ROUTE.progress_pct(0.0) == 0.0
    drive(controller, 200)
    assert ROUTE.progress_pct(controller.position_m) == pytest.approx(100.0)


def test_next_waypoint_advances_with_position() -> None:
    route = Route("r", [Waypoint("A", 0.0), Waypoint("B", 5.0), Waypoint("C", 10.0)])
    assert route.next_waypoint(0.0).name == "B"
    assert route.next_waypoint(6.0).name == "C"
    assert route.next_waypoint(10.0).name == "C"


def test_progress_is_clamped_outside_the_route() -> None:
    route = Route("r", [Waypoint("A", 0.0), Waypoint("B", 10.0)])
    assert route.progress_pct(-5.0) == 0.0
    assert route.progress_pct(50.0) == 100.0


def test_accepts_a_new_mission_after_arrival(controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    drive(controller, 200)
    assert controller.state is VehicleState.ARRIVED

    assert controller.accept_mission(MISSION) is True
    drive(controller, 200)
    assert controller.state is VehicleState.ARRIVED


def test_a_new_mission_does_not_recharge_the_battery(controller: AGVController) -> None:
    # The battery model drains with distance_travelled_m, so it must accumulate.
    controller.accept_mission(MISSION)
    drive(controller, 200)
    travelled = controller.distance_travelled_m

    controller.accept_mission(MISSION)
    assert controller.position_m == 0.0
    assert controller.distance_travelled_m == travelled


def test_warnings_are_reported_again_on_a_new_mission(controller: AGVController) -> None:
    for _ in range(2):
        controller.accept_mission(MISSION)
        drive(controller, 200, battery=24.0)
        codes = [event.code for event in controller.drain_events()]
        assert codes.count("BATTERY_LOW") == 1


def test_stops_on_a_very_close_raw_reading_before_the_filter_reacts(
        controller: AGVController) -> None:
    controller.accept_mission(MISSION)
    frame = sensors()
    frame["lidar_front"] = SensorReading("lidar_front", 10.0, "m", 0.2, SensorStatus.OK, 0)
    controller.step(0, frame)
    assert controller.state is VehicleState.OBSTACLE_STOP
    assert controller.position_m == 0.0

    # A single spike is not latched: the vehicle continues when the path is clear.
    controller.step(1, sensors())
    assert controller.state is VehicleState.NAVIGATING


@pytest.mark.parametrize("name", ["lidar_front", "battery_soc", "motor_temp"])
def test_a_missing_sensor_triggers_the_safe_state(controller: AGVController, name: str) -> None:
    controller.accept_mission(MISSION)
    frame = sensors()
    del frame[name]
    for tick in range(SafetyLimits().max_invalid_ticks):
        assert controller.state is not VehicleState.EMERGENCY_STOP
        controller.step(tick, frame)
    assert controller.state is VehicleState.EMERGENCY_STOP
    assert name in (controller.fault_reason or "")
