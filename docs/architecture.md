# Architecture

## 1. Problem

A plant needs an AGV that transports material between the warehouse dock and an
assembly cell without a human watching it. The vehicle must read its sensors,
decide whether the route ahead is safe, move or stop accordingly, and report
what it is doing to the fleet manager at all times.

This repository is a **simulated prototype** of that vehicle. There is no
hardware: the sensors are models, the motion is integrated numerically, and the
telemetry can be written to a file or sent by HTTP or MQTT.

## 2. System diagram

```mermaid
flowchart LR
    subgraph SIM["Simulated plant"]
        OBS["Obstacles on the route"]
        ROUTE["Route: 40 m, 4 waypoints"]
    end

    subgraph SENSE["sensors.py"]
        L["LiDAR front<br/>0-12 m"]
        B["Battery SoC<br/>0-100 %"]
        T["Motor temperature<br/>-20..150 C"]
        V["Validation<br/>range / no-signal / stuck"]
        F["Median filter<br/>window = 5"]
    end

    subgraph CTRL["controller.py"]
        SAFE["Safety monitor"]
        FSM["State machine"]
        MOT["Motion integrator"]
    end

    subgraph COMM["communication.py"]
        BUS["Telemetry bus"]
        OUT["console | file | MQTT | HTTP"]
    end

    OBS --> L
    ROUTE --> L
    L --> V
    B --> V
    T --> V
    V --> F
    F --> SAFE
    SAFE --> FSM
    V -->|"raw LiDAR at 0.6 m or less"| FSM
    FSM --> MOT
    MOT -->|position, speed| L
    FSM --> BUS
    BUS --> OUT
```

The loop closes on itself: the controller's position feeds back into the LiDAR
model, which is what makes the obstacle approach realistic.

## 3. Control cycle

`main.py` runs a fixed-step loop at **10 Hz** (`dt = 0.1 s`). One cycle:

| Step | Module | What happens |
|------|--------|--------------|
| 1 | `sensors.py` | Simulate a raw value per sensor from the vehicle context |
| 2 | `sensors.py` | Validate: range check, missing signal, frozen value |
| 3 | `sensors.py` | Filter accepted values with a 5-sample median |
| 4 | `controller.py` | Evaluate safety conditions **before** anything else |
| 5 | `controller.py` | Run the state machine, set the target speed |
| 6 | `controller.py` | Integrate position, detect arrival |
| 7 | `communication.py` | Publish telemetry and any events |

Safety is evaluated first, every cycle, and can override any state. This
ordering is the single most important design decision in the controller.

## 4. State machine

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> NAVIGATING: accept_mission()
    NAVIGATING --> SLOWING: clearance <= 3.0 m
    NAVIGATING --> OBSTACLE_STOP: sudden obstacle <= 1.5 m
    SLOWING --> OBSTACLE_STOP: clearance <= 1.5 m
    OBSTACLE_STOP --> SLOWING: clearance 1.5 to 3.0 m
    OBSTACLE_STOP --> NAVIGATING: path clear
    SLOWING --> NAVIGATING: path clear
    NAVIGATING --> SLOWING: LiDAR reading missed
    NAVIGATING --> ARRIVED: within 0.15 m of the end
    SLOWING --> ARRIVED: within 0.15 m of the end
    IDLE --> EMERGENCY_STOP: fault
    NAVIGATING --> EMERGENCY_STOP: fault
    SLOWING --> EMERGENCY_STOP: fault
    OBSTACLE_STOP --> EMERGENCY_STOP: fault
    ARRIVED --> EMERGENCY_STOP: fault
    EMERGENCY_STOP --> IDLE: reset() by operator
    ARRIVED --> NAVIGATING: accept_mission()
    ARRIVED --> [*]
```

| State | Speed | Meaning |
|-------|-------|---------|
| `IDLE` | 0.0 m/s | Parked, waiting for a mission |
| `NAVIGATING` | 1.2 m/s | Cruising, path clear |
| `SLOWING` | 0.4 m/s | Obstacle ahead or LiDAR reading missed, reduced speed |
| `OBSTACLE_STOP` | 0.0 m/s | Obstacle too close, holding position, will resume |
| `ARRIVED` | 0.0 m/s | Mission delivered, ready for a new one |
| `EMERGENCY_STOP` | 0.0 m/s | **Safe state**, latched until an operator resets |

### Why three obstacle thresholds

A single stop distance either stops the vehicle too often (if set far) or too
late (if set near). Three bands separate *comfort* from *safety*:

```
  0.0 m        0.6 m           1.5 m              3.0 m          10.0 m
    |------------|---------------|------------------|--------------|
     EMERGENCY      OBSTACLE_STOP      SLOWING           NAVIGATING
     (latched)       (recoverable)    (reduced speed)    (cruise)
```

`OBSTACLE_STOP` is recoverable because a person crossing the aisle is a normal
event, not a fault. Below 0.6 m the vehicle should already have stopped, so the
obstacle was missed or appeared suddenly, and that case latches.

The three distances are fixed design assumptions for this simulation. They are
not calculated from speed, load or deceleration, and they are not validated
braking distances; a real vehicle would need that.

## 5. Safe state

`EMERGENCY_STOP` is entered when any of these is true:

| Condition | Threshold | Rationale |
|-----------|-----------|-----------|
| Obstacle extremely close | <= 0.6 m | Design assumption: too close to continue without a person |
| Sensor invalid or missing for N cycles | 5 cycles (0.5 s) | Driving blind |
| Battery critically low | <= 20 % | Must retain charge for a controlled stop |
| Motor temperature | >= 85 C | Thermal damage / fire risk |

Three properties make this a real safe state rather than a pause:

1. **Zero speed is commanded immediately**, before any other logic runs.
2. **It latches.** Conditions returning to normal do not restart the vehicle.
   Tested in `test_safe_state_is_latched`.
3. **It requires a human.** Only `reset()` clears it, and the mission is
   discarded so the vehicle cannot silently resume a half-finished transport.

A single bad reading does **not** trigger it: the controller tolerates up to 4
consecutive invalid cycles per sensor. Dropping a frame is normal on an
industrial bus; stopping a 180 kg load for every dropped frame would make the
vehicle useless. While the LiDAR is the sensor failing, the vehicle does not keep
cruising: it slows to 0.4 m/s from the first missed reading, or stays stopped if
it was stopped, and the fifth consecutive failure latches the safe state.

## 6. Data processing

Raw values are not used directly, with one exception explained below. Each sample passes two gates:

**Validation** rejects a sample outright:
- `OUT_OF_RANGE` - physically impossible for that sensor
- `NO_SIGNAL` - nothing returned, or NaN
- `STUCK` - bit-identical value for 8 consecutive cycles, which a noisy
  physical sensor never produces; it means the sensor or its bus has frozen

**Median filtering** smooths accepted samples over a 5-sample window. A median
was chosen over a moving average because it rejects a single outlier
completely, while an average lets 20 % of a spike through. For a distance
sensor that drives a braking decision, that difference matters.

The median needs about 0.2 s to follow a sudden change, which is too slow for an
obstacle that appears right in front. For that reason a **raw** LiDAR reading at
0.6 m or less stops the vehicle in the same cycle (`OBSTACLE_STOP`). The latched
`EMERGENCY_STOP` still waits for the filtered value, so a single spike causes a
short stop and not a fault that needs a person.

The filter also has a short warm-up: the filter lags for the first few cycles until its
window fills. This is visible in `test_lidar_distance_shrinks_as_the_vehicle_approaches`.

## 7. Module responsibilities

| Module | Owns | Does **not** |
|--------|------|--------------|
| `sensors.py` | Simulation, validation, filtering, fault injection | Know about states or missions |
| `controller.py` | Mission handling, state machine, safety, motion | Perform any I/O |
| `communication.py` | Transports and topic naming | Know what the data means |
| `main.py` | Wiring, scenarios, CLI, summary output | Contain control logic |

The controller performing no I/O is what makes the 54 tests fast and
deterministic: they feed it synthetic readings and inspect the resulting state.

## 8. Communication

```
agv/agv-01/telemetry   one message per control cycle (10 Hz)
agv/agv-01/events      state changes, warnings, faults
agv/agv-01/mission     mission lifecycle
```

Telemetry payload, one line of `examples/telemetry.jsonl`:

```json
{
  "topic": "agv/agv-01/telemetry",
  "tick": 128,
  "state": "SLOWING",
  "mission_id": "M-2027-0114",
  "position_m": 15.4,
  "speed_mps": 0.4,
  "progress_pct": 38.5,
  "next_waypoint": "CROSSING_B",
  "fault_reason": null,
  "sensors": {
    "lidar_front": {"name": "lidar_front", "value": 2.865, "raw": 2.626, "unit": "m", "status": "OK"},
    "battery_soc": {"name": "battery_soc", "value": 91.227, "raw": 91.256, "unit": "%", "status": "OK"},
    "motor_temp":  {"name": "motor_temp",  "value": 64.351, "raw": 64.618, "unit": "C", "status": "OK"}
  }
}
```

Transports are interchangeable because they all implement `Publisher.publish`.
The default is `file`, so the project runs with no broker and no dependencies;
`--transport mqtt` publishes to an MQTT broker, but it has not been tested with a
real one.

## 9. Design decisions and trade-offs

**Fixed-step simulation instead of real time.** A 10 Hz fixed step makes every
run reproducible for a given seed, which is what allows the scenarios to be
regression-tested. Real-time scheduling would add jitter and prove nothing.

**One-dimensional route.** Position is distance along a predefined path rather
than an (x, y, theta) pose. The assessment asks for a *predefined route*, and
the state machine, safety logic and reporting are identical either way. Adding
2D navigation would have grown the code without exercising any new requirement.

**Latching safe state.** The alternative - auto-resume once conditions clear -
is simpler and more convenient, and it is the wrong choice for a vehicle moving
a 180 kg load near people. A fault means something is unexplained, and an
unexplained fault deserves a human.

**Fault injection in the sensor layer.** Faults are injected where the data
originates, not by mocking the controller, so the fault travels the same path a
real one would: simulate, validate, filter, decide.
