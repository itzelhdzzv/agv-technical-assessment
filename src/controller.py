"""Mission handling, state machine and safety logic for the AGV.

The controller is pure logic: it receives validated sensor readings and returns
a status record. It performs no I/O, which is what makes it directly testable
(see ``tests/test_controller.py``).

State machine
-------------

    IDLE ──accept_mission()──► NAVIGATING ──arrival──► ARRIVED
                                   │  ▲
                 obstacle < 3.0 m  │  │ path clear
                                   ▼  │
                                SLOWING
                                   │  ▲
                 obstacle < 1.5 m  │  │ path clear
                                   ▼  │
                             OBSTACLE_STOP

    any state ──fault / obstacle < 0.6 m──► EMERGENCY_STOP  (latched)
    EMERGENCY_STOP ──reset()──► IDLE

``EMERGENCY_STOP`` is the safe state: drive power is commanded to zero, the
mission is suspended and the vehicle will not move again until an operator
calls :meth:`AGVController.reset`. Latching is deliberate - an AGV that
silently resumes after a fault is a hazard on a plant floor.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, List, Optional

from sensors import SensorReading, SensorStatus


class VehicleState(str, Enum):
    IDLE = "IDLE"
    NAVIGATING = "NAVIGATING"
    SLOWING = "SLOWING"
    OBSTACLE_STOP = "OBSTACLE_STOP"
    ARRIVED = "ARRIVED"
    EMERGENCY_STOP = "EMERGENCY_STOP"


@dataclass(frozen=True)
class Waypoint:
    name: str
    position_m: float


@dataclass(frozen=True)
class Route:
    """A predefined path, expressed as distance along a fixed track."""

    name: str
    waypoints: List[Waypoint]

    @property
    def length_m(self) -> float:
        return self.waypoints[-1].position_m

    def next_waypoint(self, position_m: float) -> Waypoint:
        for wp in self.waypoints:
            if wp.position_m > position_m + 1e-9:
                return wp
        return self.waypoints[-1]

    def progress_pct(self, position_m: float) -> float:
        if self.length_m <= 0:
            return 100.0
        return max(0.0, min(100.0, 100.0 * position_m / self.length_m))


@dataclass(frozen=True)
class Mission:
    """A transport order handed to the vehicle by the fleet manager."""

    mission_id: str
    payload: str
    origin: str
    destination: str
    route: Route


@dataclass(frozen=True)
class SafetyLimits:
    """Every threshold the controller uses, in one auditable place.

    These are fixed design assumptions for the simulation. They are not
    computed from speed or load, nor validated against a real vehicle.
    """

    slow_distance_m: float = 3.0
    stop_distance_m: float = 1.5
    emergency_distance_m: float = 0.6
    battery_warn_pct: float = 25.0
    battery_critical_pct: float = 12.0
    temp_warn_c: float = 75.0
    temp_critical_c: float = 85.0
    max_invalid_ticks: int = 5
    cruise_speed_mps: float = 1.2
    slow_speed_mps: float = 0.4
    arrival_tolerance_m: float = 0.15


@dataclass
class Event:
    """Something worth putting in the vehicle log."""

    tick: int
    severity: str          # INFO | WARNING | CRITICAL
    code: str
    message: str

    def to_dict(self) -> Dict[str, object]:
        return {
            "tick": self.tick,
            "severity": self.severity,
            "code": self.code,
            "message": self.message,
        }


class AGVController:
    """Single-cycle controller: ``step()`` is called once per control tick."""

    def __init__(self, limits: Optional[SafetyLimits] = None, dt_s: float = 0.1) -> None:
        self.limits = limits or SafetyLimits()
        self.dt_s = dt_s

        self.state: VehicleState = VehicleState.IDLE
        self.mission: Optional[Mission] = None
        self.position_m: float = 0.0
        self.speed_mps: float = 0.0
        self.distance_travelled_m: float = 0.0
        self.tick: int = 0

        self.fault_reason: Optional[str] = None
        self._invalid_streak: Dict[str, int] = {}
        self._events: List[Event] = []

    # ------------------------------------------------------------------
    # mission handling
    # ------------------------------------------------------------------
    def accept_mission(self, mission: Mission) -> bool:
        """Accept a transport mission. Refused unless the vehicle is IDLE."""
        if self.state is not VehicleState.IDLE:
            self._log("WARNING", "MISSION_REFUSED",
                      f"Mission {mission.mission_id} refused in state {self.state.value}")
            return False

        self.mission = mission
        self.position_m = 0.0
        self.distance_travelled_m = 0.0
        self.state = VehicleState.NAVIGATING
        self._log("INFO", "MISSION_ACCEPTED",
                  f"Mission {mission.mission_id}: {mission.payload} "
                  f"from {mission.origin} to {mission.destination} "
                  f"({mission.route.length_m:.1f} m)")
        return True

    def reset(self) -> None:
        """Operator acknowledgement: clear the latched safe state."""
        if self.state is not VehicleState.EMERGENCY_STOP:
            return
        self._log("INFO", "RESET", f"Safe state cleared (was: {self.fault_reason})")
        self.state = VehicleState.IDLE
        self.fault_reason = None
        self.mission = None
        self.speed_mps = 0.0
        self._invalid_streak.clear()

    # ------------------------------------------------------------------
    # control cycle
    # ------------------------------------------------------------------
    def step(self, tick: int, readings: Dict[str, SensorReading]) -> Dict[str, object]:
        self.tick = tick

        fault = self._check_safety(readings)
        if fault is not None:
            self._enter_safe_state(fault)
        elif self.state is not VehicleState.EMERGENCY_STOP:
            self._run_navigation(readings)

        self._apply_motion()
        return self.status()

    # -- safety ---------------------------------------------------------
    def _check_safety(self, readings: Dict[str, SensorReading]) -> Optional[str]:
        """Return a fault reason, or ``None`` when it is safe to keep driving."""
        if self.state is VehicleState.EMERGENCY_STOP:
            return None  # already latched; do not re-trigger every tick

        # 1. Sensor integrity. A sensor may glitch for a cycle or two, but a
        #    sustained invalid stream means we are driving blind.
        for name, reading in readings.items():
            if reading.is_valid:
                self._invalid_streak[name] = 0
                continue
            streak = self._invalid_streak.get(name, 0) + 1
            self._invalid_streak[name] = streak
            if streak >= self.limits.max_invalid_ticks:
                return (f"Sensor '{name}' invalid for {streak} consecutive cycles "
                        f"({reading.status.value})")

        # 2. Hard obstacle: too close to stop gracefully.
        lidar = readings.get("lidar_front")
        if lidar is not None and lidar.is_valid and lidar.value is not None:
            if lidar.value <= self.limits.emergency_distance_m:
                return f"Obstacle at {lidar.value:.2f} m (emergency threshold)"

        # 3. Battery too low to guarantee a controlled stop at the dock.
        battery = readings.get("battery_soc")
        if battery is not None and battery.is_valid and battery.value is not None:
            if battery.value <= self.limits.battery_critical_pct:
                return f"Battery critically low ({battery.value:.1f} %)"

        # 4. Drive motor overheating.
        temp = readings.get("motor_temp")
        if temp is not None and temp.is_valid and temp.value is not None:
            if temp.value >= self.limits.temp_critical_c:
                return f"Motor temperature {temp.value:.1f} C above limit"

        return None

    def _enter_safe_state(self, reason: str) -> None:
        if self.state is VehicleState.EMERGENCY_STOP:
            return
        self.state = VehicleState.EMERGENCY_STOP
        self.fault_reason = reason
        self.speed_mps = 0.0
        self._log("CRITICAL", "SAFE_STATE", f"Entered safe state: {reason}")

    # -- navigation ------------------------------------------------------
    def _run_navigation(self, readings: Dict[str, SensorReading]) -> None:
        if self.state in (VehicleState.IDLE, VehicleState.ARRIVED) or self.mission is None:
            self.speed_mps = 0.0
            return

        self._emit_warnings(readings)

        lidar = readings.get("lidar_front")
        clearance = (lidar.value
                     if lidar is not None and lidar.is_valid and lidar.value is not None
                     else None)

        previous = self.state

        if clearance is None:
            # Blind for this cycle: never speed up. A stopped vehicle stays
            # stopped; a moving one slows down until the LiDAR answers again
            # or _check_safety latches the safe state.
            if self.state is not VehicleState.OBSTACLE_STOP:
                self.state = VehicleState.SLOWING
                self.speed_mps = self.limits.slow_speed_mps
        elif clearance <= self.limits.stop_distance_m:
            self.state = VehicleState.OBSTACLE_STOP
            self.speed_mps = 0.0
        elif clearance <= self.limits.slow_distance_m:
            self.state = VehicleState.SLOWING
            self.speed_mps = self.limits.slow_speed_mps
        else:
            self.state = VehicleState.NAVIGATING
            self.speed_mps = self.limits.cruise_speed_mps

        if previous is not self.state:
            self._log_transition(previous, clearance)

    def _emit_warnings(self, readings: Dict[str, SensorReading]) -> None:
        battery = readings.get("battery_soc")
        if (battery is not None and battery.is_valid and battery.value is not None
                and battery.value <= self.limits.battery_warn_pct):
            self._log_once("WARNING", "BATTERY_LOW",
                           f"Battery at {battery.value:.1f} % - schedule charging")

        temp = readings.get("motor_temp")
        if (temp is not None and temp.is_valid and temp.value is not None
                and temp.value >= self.limits.temp_warn_c):
            self._log_once("WARNING", "TEMP_HIGH",
                           f"Motor temperature {temp.value:.1f} C")

    def _log_transition(self, previous: VehicleState, clearance: Optional[float]) -> None:
        detail = "no LiDAR reading" if clearance is None else f"clearance {clearance:.2f} m"
        severity = "WARNING" if self.state is VehicleState.OBSTACLE_STOP else "INFO"
        self._log(severity, "STATE_CHANGE",
                  f"{previous.value} -> {self.state.value} ({detail})")

    # -- motion ----------------------------------------------------------
    def _apply_motion(self) -> None:
        if self.mission is None or self.speed_mps <= 0.0:
            return

        delta = self.speed_mps * self.dt_s
        self.position_m += delta
        self.distance_travelled_m += delta

        goal = self.mission.route.length_m
        if self.position_m >= goal - self.limits.arrival_tolerance_m:
            self.position_m = goal
            self.speed_mps = 0.0
            self.state = VehicleState.ARRIVED
            self._log("INFO", "MISSION_COMPLETE",
                      f"Mission {self.mission.mission_id} delivered at "
                      f"{self.mission.destination}")

    # ------------------------------------------------------------------
    # reporting
    # ------------------------------------------------------------------
    def status(self) -> Dict[str, object]:
        route = self.mission.route if self.mission else None
        return {
            "tick": self.tick,
            "state": self.state.value,
            "mission_id": self.mission.mission_id if self.mission else None,
            "position_m": round(self.position_m, 3),
            "speed_mps": round(self.speed_mps, 3),
            "progress_pct": round(route.progress_pct(self.position_m), 1) if route else 0.0,
            "next_waypoint": route.next_waypoint(self.position_m).name if route else None,
            "fault_reason": self.fault_reason,
        }

    def drain_events(self) -> List[Event]:
        """Return the events logged since the last call and clear the buffer."""
        events, self._events = self._events, []
        return events

    def _log(self, severity: str, code: str, message: str) -> None:
        self._events.append(Event(self.tick, severity, code, message))

    def _log_once(self, severity: str, code: str, message: str) -> None:
        """Avoid flooding the log with the same warning on every tick."""
        if any(e.code == code for e in self._events):
            return
        if not hasattr(self, "_seen_codes"):
            self._seen_codes = set()
        if code in self._seen_codes:
            return
        self._seen_codes.add(code)
        self._log(severity, code, message)
