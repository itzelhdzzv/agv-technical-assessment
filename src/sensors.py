"""Simulated sensors with validation, filtering and fault injection."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import Enum
from typing import Deque, Dict, List, Optional, Tuple

import random


class SensorStatus(str, Enum):
    OK = "OK"
    NO_SIGNAL = "NO_SIGNAL"
    OUT_OF_RANGE = "OUT_OF_RANGE"
    STUCK = "STUCK"


@dataclass(frozen=True)
class SensorReading:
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
    tick: int = 0
    position_m: float = 0.0
    speed_mps: float = 0.0
    distance_travelled_m: float = 0.0


@dataclass
class Fault:
    kind: SensorStatus
    start_tick: int
    end_tick: int

    def active(self, tick: int) -> bool:
        return self.start_tick <= tick < self.end_tick


class MedianFilter:
    """Sliding median. Unlike an average, it discards a single spike completely."""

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
    """Simulates a raw value, validates it, then filters it."""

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

    def inject(self, kind: SensorStatus, start_tick: int, duration: int) -> None:
        self._faults.append(Fault(kind, start_tick, start_tick + duration))

    def _active_fault(self, tick: int) -> Optional[Fault]:
        for fault in self._faults:
            if fault.active(tick):
                return fault
        return None

    def _simulate(self, ctx: VehicleContext) -> float:
        raise NotImplementedError

    def _apply_noise(self, value: float) -> float:
        if self.noise <= 0:
            return value
        return value + self.rng.gauss(0.0, self.noise)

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

        # Real readings always carry some noise, so a constant value means
        # the sensor or its bus has frozen.
        if self._last_raw is not None and abs(raw - self._last_raw) < 1e-9:
            self._repeat_count += 1
        else:
            self._repeat_count = 0
        if self._repeat_count >= self.stuck_limit:
            return SensorStatus.STUCK

        return SensorStatus.OK


class LidarSensor(SimulatedSensor):
    """Distance to the nearest obstacle ahead, capped at MAX_RANGE_M."""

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

    def _apply_noise(self, value: float) -> float:
        # Noise must not push a full or empty battery out of range. The excess is
        # reflected, not clipped: a clipped value repeats and would look STUCK.
        noisy = super()._apply_noise(value)
        if noisy > self.max_valid:
            return 2 * self.max_valid - noisy
        return abs(noisy)


class MotorTemperatureSensor(SimulatedSensor):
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
        # First-order model: approaches a target that depends on speed.
        target = self.ambient_c + 22.0 * ctx.speed_mps
        self._temp += (target - self._temp) * 0.08
        return self._temp


class SensorArray:
    def __init__(self, sensors: List[SimulatedSensor]) -> None:
        self._sensors = {s.name: s for s in sensors}

    def __getitem__(self, name: str) -> SimulatedSensor:
        return self._sensors[name]

    @property
    def names(self) -> List[str]:
        return list(self._sensors)

    def read_all(self, ctx: VehicleContext) -> Dict[str, SensorReading]:
        return {name: sensor.read(ctx) for name, sensor in self._sensors.items()}
