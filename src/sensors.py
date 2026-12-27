"""Simulated sensor layer for the AGV prototype.

This module owns three responsibilities, kept deliberately separate from the
control logic in ``controller.py``:

1. **Simulation** - produce physically plausible raw values for each sensor,
   driven by the vehicle context (position, speed) and the active scenario.
2. **Validation** - decide whether a raw value can be trusted at all
   (range check, missing signal, frozen signal).
3. **Filtering** - smooth accepted values with a median filter so that a
   single noisy sample never drives a state change on its own.

The controller only ever sees :class:`SensorReading` objects, so it never has
to know whether the data came from a simulation, a real LiDAR or a CAN bus.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from enum import Enum
from typing import Deque, Dict, List, Optional, Tuple

import random


class SensorStatus(str, Enum):
    """Outcome of validating a single raw sample."""

    OK = "OK"
    NO_SIGNAL = "NO_SIGNAL"          # the sensor returned nothing at all
    OUT_OF_RANGE = "OUT_OF_RANGE"    # physically impossible value
    STUCK = "STUCK"                  # identical value repeated for too long


@dataclass(frozen=True)
class SensorReading:
    """A validated and filtered sample from one sensor."""

    name: str
    value: Optional[float]
    unit: str
    raw: Optional[float]
    status: SensorStatus
    tick: int

    @property
    def is_valid(self) -> bool:
        return self.status is SensorStatus.OK

    def to_dict(self) -> Dict[str, object]:
        return {
            "name": self.name,
            "value": None if self.value is None else round(self.value, 3),
            "raw": None if self.raw is None else round(self.raw, 3),
            "unit": self.unit,
            "status": self.status.value,
        }


@dataclass
class VehicleContext:
    """What the sensors need to know about the vehicle to simulate a reading."""

    tick: int = 0
    position_m: float = 0.0
    speed_mps: float = 0.0
    distance_travelled_m: float = 0.0


@dataclass
class Fault:
    """A fault window injected into a sensor by a scenario."""

    kind: SensorStatus
    start_tick: int
    end_tick: int

    def active(self, tick: int) -> bool:
        return self.start_tick <= tick < self.end_tick


class MedianFilter:
    """Odd-sized sliding median - rejects single-sample spikes."""

    def __init__(self, window: int = 5) -> None:
        if window % 2 == 0:
            raise ValueError("median filter window must be odd")
        self.window = window
        self._samples: Deque[float] = deque(maxlen=window)

    def push(self, value: float) -> float:
        self._samples.append(value)
        ordered = sorted(self._samples)
        return ordered[len(ordered) // 2]

    def reset(self) -> None:
        self._samples.clear()


class SimulatedSensor:
    """Base class: simulate, validate, filter."""

    def __init__(
        self,
        name: str,
        unit: str,
        valid_range: Tuple[float, float],
        noise: float = 0.0,
        window: int = 5,
        stuck_limit: int = 8,
        rng: Optional[random.Random] = None,
    ) -> None:
        self.name = name
        self.unit = unit
        self.min_valid, self.max_valid = valid_range
        self.noise = noise
        self.stuck_limit = stuck_limit
        self.rng = rng or random.Random(0)
        self._filter = MedianFilter(window)
        self._faults: List[Fault] = []
        self._last_raw: Optional[float] = None
        self._repeat_count = 0

    # -- scenario hooks ---------------------------------------------------
    def inject(self, kind: SensorStatus, start_tick: int, duration: int) -> None:
        self._faults.append(Fault(kind, start_tick, start_tick + duration))

    def _active_fault(self, tick: int) -> Optional[Fault]:
        for fault in self._faults:
            if fault.active(tick):
                return fault
        return None

    # -- simulation -------------------------------------------------------
    def _simulate(self, ctx: VehicleContext) -> float:
        raise NotImplementedError

    def _apply_noise(self, value: float) -> float:
        if self.noise <= 0:
            return value
        return value + self.rng.gauss(0.0, self.noise)

    # -- public API -------------------------------------------------------
    def read(self, ctx: VehicleContext) -> SensorReading:
        fault = self._active_fault(ctx.tick)

        if fault is not None and fault.kind is SensorStatus.NO_SIGNAL:
            return SensorReading(self.name, None, self.unit, None,
                                 SensorStatus.NO_SIGNAL, ctx.tick)

        raw = self._apply_noise(self._simulate(ctx))

        if fault is not None and fault.kind is SensorStatus.OUT_OF_RANGE:
            raw = self.max_valid * 10.0
        if fault is not None and fault.kind is SensorStatus.STUCK and self._last_raw is not None:
            raw = self._last_raw

        status = self._validate(raw)
        if status is not SensorStatus.OK:
            self._last_raw = raw
            return SensorReading(self.name, None, self.unit, raw, status, ctx.tick)

        value = self._filter.push(raw)
        self._last_raw = raw
        return SensorReading(self.name, value, self.unit, raw, SensorStatus.OK, ctx.tick)

    def _validate(self, raw: float) -> SensorStatus:
        if raw != raw:  # NaN
            return SensorStatus.NO_SIGNAL
        if not (self.min_valid <= raw <= self.max_valid):
            return SensorStatus.OUT_OF_RANGE

        # A real sensor always dithers a little. A perfectly frozen value for
        # many consecutive ticks means the sensor or its bus has died.
        if self._last_raw is not None and abs(raw - self._last_raw) < 1e-9:
            self._repeat_count += 1
        else:
            self._repeat_count = 0
        if self._repeat_count >= self.stuck_limit:
            return SensorStatus.STUCK

        return SensorStatus.OK


class LidarSensor(SimulatedSensor):
    """Front-facing distance sensor. Reports metres to the nearest obstacle."""

    MAX_RANGE_M = 10.0

    def __init__(self, obstacles: List[Tuple[float, float]], rng: Optional[random.Random] = None) -> None:
        super().__init__(
            name="lidar_front",
            unit="m",
            valid_range=(0.0, 12.0),
            noise=0.02,
            window=5,
            rng=rng,
        )
        # Each obstacle is (position_m_along_route, length_m).
        self.obstacles = obstacles

    def _simulate(self, ctx: VehicleContext) -> float:
        distances = [
            (start - ctx.position_m)
            for start, _length in self.obstacles
            if start >= ctx.position_m
        ]
        if not distances:
            return self.MAX_RANGE_M
        return min(min(distances), self.MAX_RANGE_M)


class BatterySensor(SimulatedSensor):
    """State of charge, drains with distance travelled."""

    def __init__(self, initial_pct: float = 92.0, drain_per_m: float = 0.05,
                 rng: Optional[random.Random] = None) -> None:
        super().__init__(
            name="battery_soc",
            unit="%",
            valid_range=(0.0, 100.0),
            noise=0.05,
            window=5,
            rng=rng,
        )
        self.initial_pct = initial_pct
        self.drain_per_m = drain_per_m

    def _simulate(self, ctx: VehicleContext) -> float:
        level = self.initial_pct - self.drain_per_m * ctx.distance_travelled_m
        return max(0.0, min(100.0, level))


class MotorTemperatureSensor(SimulatedSensor):
    """Drive motor temperature. Rises with sustained speed."""

    def __init__(self, ambient_c: float = 38.0, rng: Optional[random.Random] = None) -> None:
        super().__init__(
            name="motor_temp",
            unit="C",
            valid_range=(-20.0, 150.0),
            noise=0.3,
            window=5,
            rng=rng,
        )
        self.ambient_c = ambient_c
        self._temp = ambient_c

    def _simulate(self, ctx: VehicleContext) -> float:
        # First-order thermal model: heats while driving, cools when stopped.
        target = self.ambient_c + 22.0 * ctx.speed_mps
        self._temp += (target - self._temp) * 0.08
        return self._temp


class SensorArray:
    """Reads every sensor once per control cycle."""

    def __init__(self, sensors: List[SimulatedSensor]) -> None:
        self._sensors = {s.name: s for s in sensors}

    def __getitem__(self, name: str) -> SimulatedSensor:
        return self._sensors[name]

    @property
    def names(self) -> List[str]:
        return list(self._sensors)

    def read_all(self, ctx: VehicleContext) -> Dict[str, SensorReading]:
        return {name: sensor.read(ctx) for name, sensor in self._sensors.items()}
