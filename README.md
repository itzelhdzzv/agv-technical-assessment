# AGV Simulation

**Itzel Hernández Vargas** · Technical assessment, AGV track · [Project page](https://itzelhdzzv.github.io/agv-technical-assessment/)

A software prototype of an Automated Guided Vehicle (AGV). It receives a transport mission, follows a route, reacts to obstacles, and stops when something is wrong.

## 1. Problem description

A plant needs to move a 180 kg pallet from the warehouse to an assembly cell without a driver. The AGV must follow a route, detect obstacles, stop in unsafe conditions, and report its status and position.

## 2. Solution architecture

```text
sensors.py  -->  controller.py  -->  communication.py
 measure           decide             save or send
```

- **sensors.py:** Simulates the LiDAR, battery and motor temperature, and checks the readings.
- **controller.py:** Decides if the AGV moves, slows down or stops.
- **communication.py:** Saves the data to a file or sends it by HTTP or MQTT.
- **main.py:** Connects everything and runs the five scenarios.

### AGV states

| State | Meaning |
|---|---|
| `IDLE` | Waiting for a mission |
| `NAVIGATING` | Moving at 1.2 m/s |
| `SLOWING` | Moving at 0.4 m/s: obstacle at 3.0 m or less, or a missed LiDAR reading |
| `OBSTACLE_STOP` | Stopped: obstacle at 1.5 m or less. Continues when the path is clear |
| `ARRIVED` | Mission completed. Can accept a new mission |
| `EMERGENCY_STOP` | Safe state. Stays stopped until a person resets it |

The AGV enters `EMERGENCY_STOP` when:

- An obstacle is at 0.6 m or less.
- A sensor fails, or sends nothing, five times in a row.
- The battery is at 20% or less.
- The motor is at 85 °C or more.

These limits are design assumptions, not measured braking distances.

More details and diagrams: [`docs/architecture.md`](docs/architecture.md).

## 3. Technologies used

- **Python:** Simulation and control logic.
- **pytest:** Automated tests.
- **JSON, HTTP and MQTT (optional):** Data output.
- **HTML, JavaScript and Three.js:** Project page and 3D animation.
- **Git, GitHub and GitHub Pages:** Repository and public page.

## 4. Installation

Requires Python 3.7 or newer.

```bash
git clone https://github.com/itzelhdzzv/agv-technical-assessment.git
cd agv-technical-assessment
pip install -r requirements.txt
```

## 5. Run instructions

Run a specific scenario:

```bash
python src/main.py --scenario obstacle
```

List available scenarios:

```bash
python src/main.py --list-scenarios
```

Available scenarios:

- `nominal`
- `obstacle`
- `sensor_fault`
- `low_battery`
- `overheat`

Results are saved in `examples/`.

To send results by HTTP:

```bash
python src/main.py --scenario nominal --transport http --endpoint <URL>
```

## 6. Sample results

| Scenario | Final state | Position | What happens |
|---|---|---:|---|
| `nominal` | `ARRIVED` | 40 m | Completes the route |
| `obstacle` | `ARRIVED` | 40 m | Slows down, stops, and continues when the path is clear |
| `sensor_fault` | `EMERGENCY_STOP` | 14.56 m | Stops after five missed LiDAR readings |
| `low_battery` | `EMERGENCY_STOP` | 32.16 m | Battery reaches 20% |
| `overheat` | `EMERGENCY_STOP` | 3.24 m | Motor reaches 85.2 °C |

The project page shows a 3D replay of these recorded results.

## 7. Tests performed

Run the automated tests:

```bash
pytest -v
```

**54 automated tests:** 38 for the controller and 16 for the sensors.

They check that the AGV:

- Slows down and stops for obstacles.
- Tolerates one bad reading, but stops after five.
- Stops with low battery or a hot motor.
- Does not restart by itself after an emergency stop.
- Stops at once if an obstacle appears very close.
- Accepts a new mission after completing one.

## 8. Known limitations

- The route is a straight line, so the AGV cannot go around obstacles.
- The sensors are simulated.
- The safety distances are fixed. They do not depend on speed or load.
- The filter adds about 0.2 s before the AGV reacts to a sudden obstacle, unless it is at 0.6 m or less.
- Every mission starts at the origin. The trip back is not simulated.
- The MQTT option has not been tested with a real broker.
- If the HTTP connection fails, the program stops with an error.

### Future improvements

- Go to the charger at 20% battery, then continue the mission or alert a person.
- Make a sound when there is an obstacle.
- Stop at pedestrian crossings and check the traffic light.
- Use a visual marker for more precise docking.
- Send a Modbus signal to the cobot on arrival, so it can start working.
- Use a longer route and Node-RED for communication.

## 9. AI tools used

- **Claude Code:** I used it as a development assistant throughout the project:
  - **Code:** It helped me implement and refine the Python code, explore implementation approaches and organize the project structure.
  - **Project page:** It helped me develop the website, including its layout and animations.
  - **Writing:** It helped me write all the English text, including this README and the documentation, and the project page in English and Spanish.
  - **Git and GitHub:** It helped me upload the files and publish the page.
- **ChatGPT:** I used it to review the project website and get suggestions for improvements.

I defined the project requirements, made decisions about the features and their behavior, and selected what to implement. Throughout development, I ran the program, reviewed the code and test results, evaluated its behavior and requested adjustments when needed. The proposed future improvements reflect my own ideas.
