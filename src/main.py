"""Entry point: wires sensors, controller and transport into a simulation run.

Usage
-----
    python src/main.py                          # nominal mission
    python src/main.py --scenario obstacle      # obstacle on the route
    python src/main.py --scenario sensor_fault  # LiDAR dies mid-mission
    python src/main.py --scenario low_battery   # battery below the safe limit
    python src/main.py --scenario overheat      # drive motor overheats
    python src/main.py --list-scenarios

Every run is deterministic for a given ``--seed``, so results are reproducible.
"""

from __future__ import annotations

import argparse
import json
import random
import sys
from pathlib import Path
from typing import Dict, List, Tuple

# Allow 'python src/main.py' to resolve sibling modules without installation.
sys.path.insert(0, str(Path(__file__).resolve().parent))

from communication import TelemetryBus, build_publisher          # noqa: E402
from controller import (AGVController, Mission, Route,           # noqa: E402
                        SafetyLimits, VehicleState, Waypoint)
from sensors import (BatterySensor, LidarSensor,                 # noqa: E402
                     MotorTemperatureSensor, SensorArray,
                     SensorStatus, VehicleContext)

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_LOG = REPO_ROOT / "examples" / "telemetry.jsonl"
DEFAULT_SUMMARY = REPO_ROOT / "examples" / "sample_output.json"

# The plant route the vehicle is commissioned for: a straight 40 m aisle
# between the warehouse dock and the assembly cell, with two intermediate
# waypoints that the fleet manager uses for traffic control.
PLANT_ROUTE = Route(
    name="dock-to-assembly",
    waypoints=[
        Waypoint("WH_DOCK", 0.0),
        Waypoint("AISLE_A", 12.0),
        Waypoint("CROSSING_B", 26.0),
        Waypoint("ASSEMBLY_CELL_3", 40.0),
    ],
)

SCENARIOS: Dict[str, str] = {
    "nominal": "Clear route, mission completes end to end.",
    "obstacle": "Pallet left in the aisle: slow down, stop, resume when cleared.",
    "sensor_fault": "LiDAR stops responding mid-route: vehicle enters the safe state.",
    "low_battery": "Battery drains below the critical limit during the mission.",
    "overheat": "Drive motor temperature exceeds its limit.",
}


def build_world(scenario: str, seed: int) -> Tuple[SensorArray, List[Tuple[float, float]]]:
    """Create the sensor array and the obstacle list for a scenario."""
    rng = random.Random(seed)

    # (position_m, length_m) along the route.
    obstacles: List[Tuple[float, float]] = []
    battery_start, drain = 92.0, 0.05
    ambient = 38.0

    if scenario == "obstacle":
        obstacles = [(18.0, 1.2)]
    elif scenario == "low_battery":
        battery_start, drain = 20.0, 0.25
    elif scenario == "overheat":
        ambient = 62.0

    lidar = LidarSensor(obstacles=obstacles, rng=rng)
    battery = BatterySensor(initial_pct=battery_start, drain_per_m=drain, rng=rng)
    motor = MotorTemperatureSensor(ambient_c=ambient, rng=rng)

    if scenario == "sensor_fault":
        # The LiDAR goes silent 120 cycles in and never recovers.
        lidar.inject(SensorStatus.NO_SIGNAL, start_tick=120, duration=10_000)

    return SensorArray([lidar, battery, motor]), obstacles


def clear_obstacles(sensors: SensorArray, tick: int) -> None:
    """A human removes the pallet from the aisle."""
    lidar = sensors["lidar_front"]
    if getattr(lidar, "obstacles", None):
        lidar.obstacles = []


def run(scenario: str = "nominal", max_ticks: int = 600, seed: int = 42,
        transport: str = "file", broker: str = "localhost",
        endpoint: str | None = None, verbose: bool = False,
        log_path: Path = DEFAULT_LOG,
        summary_path: Path = DEFAULT_SUMMARY) -> Dict[str, object]:
    """Run one mission and return the summary that gets written to disk."""

    if scenario not in SCENARIOS:
        raise ValueError(f"Unknown scenario '{scenario}'. "
                         f"Choose from: {', '.join(SCENARIOS)}")

    sensors, obstacles = build_world(scenario, seed)
    controller = AGVController(limits=SafetyLimits(), dt_s=0.1)
    bus = TelemetryBus(
        build_publisher(transport, log_path, broker, endpoint, verbose),
        vehicle_id="agv-01")

    mission = Mission(
        mission_id="M-2027-0114",
        payload="Pallet of housings, 180 kg",
        origin="WH_DOCK",
        destination="ASSEMBLY_CELL_3",
        route=PLANT_ROUTE,
    )

    print(f"\nScenario: {scenario} - {SCENARIOS[scenario]}")
    print(f"Route:    {mission.route.name} ({mission.route.length_m:.0f} m, "
          f"{len(mission.route.waypoints)} waypoints)\n")

    bus.mission({
        "event": "DISPATCHED",
        "mission_id": mission.mission_id,
        "payload": mission.payload,
        "origin": mission.origin,
        "destination": mission.destination,
        "route_m": mission.route.length_m,
    })
    controller.accept_mission(mission)

    ctx = VehicleContext()
    obstacle_cleared_at = None
    ticks_run = 0

    for tick in range(max_ticks):
        ticks_run = tick + 1
        ctx.tick = tick
        ctx.position_m = controller.position_m
        ctx.speed_mps = controller.speed_mps
        ctx.distance_travelled_m = controller.distance_travelled_m

        # An operator clears the pallet 60 cycles after the vehicle stopped.
        if (scenario == "obstacle" and obstacle_cleared_at is None
                and controller.state is VehicleState.OBSTACLE_STOP):
            obstacle_cleared_at = tick + 60
        if obstacle_cleared_at is not None and tick == obstacle_cleared_at:
            clear_obstacles(sensors, tick)
            bus.event({"tick": tick, "severity": "INFO", "code": "OBSTACLE_CLEARED",
                       "message": "Operator removed the obstruction from the aisle"})

        readings = sensors.read_all(ctx)
        status = controller.step(tick, readings)
        status["sensors"] = {n: r.to_dict() for n, r in readings.items()}

        bus.telemetry(status)
        for event in controller.drain_events():
            bus.event(event.to_dict())

        if controller.state in (VehicleState.ARRIVED, VehicleState.EMERGENCY_STOP):
            # Hold the terminal state for a few cycles so the log shows it,
            # then end the run.
            if tick % 1 == 0:
                break

    summary = {
        "scenario": scenario,
        "description": SCENARIOS[scenario],
        "seed": seed,
        "vehicle_id": "agv-01",
        "mission": {
            "mission_id": mission.mission_id,
            "payload": mission.payload,
            "origin": mission.origin,
            "destination": mission.destination,
            "route": mission.route.name,
            "route_length_m": mission.route.length_m,
        },
        "result": {
            "final_state": controller.state.value,
            "fault_reason": controller.fault_reason,
            "ticks_executed": ticks_run,
            "simulated_seconds": round(ticks_run * controller.dt_s, 1),
            "final_position_m": round(controller.position_m, 2),
            "distance_travelled_m": round(controller.distance_travelled_m, 2),
            "progress_pct": round(
                mission.route.progress_pct(controller.position_m), 1),
            "mission_completed": controller.state is VehicleState.ARRIVED,
        },
    }

    summary_path.parent.mkdir(parents=True, exist_ok=True)
    summary_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    bus.close()

    result = summary["result"]
    print(f"\nFinal state: {result['final_state']}")
    if result["fault_reason"]:
        print(f"Reason:      {result['fault_reason']}")
    print(f"Position:    {result['final_position_m']} m "
          f"of {mission.route.length_m:.0f} m ({result['progress_pct']} %)")
    print(f"Summary ->   {summary_path}")
    if transport == "file":
        print(f"Telemetry -> {log_path}")
    print()

    return summary


def parse_args(argv: List[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Simulated AGV: mission execution, obstacle handling and safe state.")
    parser.add_argument("--scenario", default="nominal", choices=sorted(SCENARIOS),
                        help="Which situation to simulate (default: nominal)")
    parser.add_argument("--ticks", type=int, default=600,
                        help="Maximum control cycles to run (default: 600)")
    parser.add_argument("--seed", type=int, default=42,
                        help="RNG seed; the same seed reproduces the same run")
    parser.add_argument("--transport", default="file",
                        choices=["console", "file", "mqtt", "http"],
                        help="Where telemetry is published (default: file)")
    parser.add_argument("--broker", default="localhost", help="MQTT broker host")
    parser.add_argument("--endpoint", default=None, help="HTTP endpoint for POSTs")
    parser.add_argument("--verbose", action="store_true",
                        help="Also print every telemetry message")
    parser.add_argument("--list-scenarios", action="store_true",
                        help="Describe the available scenarios and exit")
    return parser.parse_args(argv)


def main(argv: List[str] | None = None) -> int:
    args = parse_args(argv)

    if args.list_scenarios:
        print("\nAvailable scenarios:\n")
        for name, description in SCENARIOS.items():
            print(f"  {name:<14} {description}")
        print()
        return 0

    run(scenario=args.scenario, max_ticks=args.ticks, seed=args.seed,
        transport=args.transport, broker=args.broker, endpoint=args.endpoint,
        verbose=args.verbose)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
