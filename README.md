# Rocket Flight Software

Modular Python flight software for a high-power amateur rocket: sensor fusion, flight-phase detection, dual-deploy recovery, and simulation.

This repository is a development and simulation stack for a rocket of about 1 m, flown on H or I class motors (Level 1) with Tripoli NL. The airframe diameter is still open; 66–76 mm is the recommended range, and the example configuration uses 76 mm. Recovery is dual deployment: a drogue at apogee and a main parachute at a set altitude, both fired by electronic charges.

> **Status:** design-stage simulation software. The pyro channels are simulated only. Do not use this to fire real ejection charges without hardware review, ground testing, and a commercial altimeter as the primary recovery controller.

## Scope: passive stability only

Stabilization is passive: fins plus a centre-of-gravity / centre-of-pressure margin. This project deliberately does **not** include active guidance, thrust vectoring, or canard control. Tripoli and NAR rules restrict active guidance, and Dutch model-rocket rules require aerodynamic surfaces that give a predictable, stable trajectory. `tools/stability.py` estimates that passive margin.

## Features

- Hardware abstraction layer for barometer, IMU, GPS and clock, with simulated sensors and configurable noise.
- Kalman filter estimating altitude, vertical velocity and vertical acceleration from barometer and accelerometer.
- Debounced flight-phase state machine: PAD/ARMED, BOOST, COAST, APOGEE, DROGUE_DESCENT, MAIN_DESCENT, LANDED.
- Dual-deploy recovery with safety interlocks and a simulated pyro interface.
- CSV flight log and event log (`flightlog`, named so it does not shadow the standard library `logging` module).
- 1-D simulator driven by a RASP `.eng` thrust curve, with drag, mass change and parachute descent.
- Barrowman centre-of-pressure and stability-margin calculator.
- One YAML file for every tunable value.

## Architecture

```mermaid
flowchart LR
    CFG[config/flight_config.yaml] --> FC
    subgraph HAL[sensors: hardware abstraction]
        BARO[Barometer]
        IMU[IMU]
        GPS[GPS]
        CLK[Clock]
    end
    BARO --> FC[flight.computer.FlightComputer]
    IMU --> FC
    GPS --> FC
    CLK --> FC
    FC --> KF[estimation: Kalman filter]
    KF --> SM[flight: phase state machine]
    SM --> REC[recovery: dual deploy + interlocks]
    REC --> PYRO[Pyro channels simulated]
    FC --> LOG[flightlog: CSV + events]
    SIM[sim: 1-D dynamics] --> BARO
    SIM --> IMU
    SIM --> GPS
    PYRO --> SIM
    STAB[tools/stability.py] --> CFG
```

Each control cycle reads the sensors, updates the Kalman filter, advances the state machine, lets the recovery logic decide whether a channel may fire, and writes the logs. The simulator closes the loop by deploying the matching parachute when a simulated channel fires.

## Quick start

Requires Python 3.11 or newer.

```bash
git clone https://github.com/marcelobaroza/rocket-flight-software.git
cd rocket-flight-software
python -m venv .venv
source .venv/bin/activate
pip install -e ".[dev]"
pytest -q
```

## Run the simulation

```bash
python -m sim.run --no-show
```

This writes `output/flight.csv`, `output/events.log`, `output/summary.json` and `output/flight.png`.

Example result with the included configuration:

| Result | Value |
| --- | --- |
| Apogee | 506.0 m at 11.12 s |
| Max velocity | 108.0 m/s at 2.54 s |
| Drogue deploy | 11.39 s at 505.6 m |
| Main deploy | 32.74 s at 179.9 m |
| Landing detected | 68.67 s |
| Drogue descent rate | about 15.9 m/s |
| Main descent rate | about 5.4 m/s |

Times are seconds from power-on. Ignition is at 1.0 s.

![Simulated dual-deploy flight](docs/sample_flight.svg)

Stability check for the example geometry:

```bash
python -m tools.stability
```

The example nose, body and fin set gives a margin of about 1.33 calibers, inside the usual 1–2 caliber target.

## Project structure

```text
config/flight_config.yaml   All tunable values
data/motors/                Example H-class RASP .eng curve (synthetic example data)
sensors/                    Abstract barometer, IMU, GPS, clock, and simulated sensors
estimation/                 Altitude / velocity / acceleration Kalman filter
flight/                     Phases, state machine, flight computer, config loader
recovery/                   Dual-deploy logic and simulated pyro channels
flightlog/                  CSV flight logger and event log
sim/                        Motor reader, 1-D dynamics, end-to-end runner, plots
tools/stability.py          Barrowman CP and stability margin
tests/                      pytest suite
docs/sample_flight.png      Sample simulation plot
.github/workflows/ci.yml    Ruff and pytest on Python 3.11-3.13
```

## Modify the configuration

Edit `config/flight_config.yaml`. You do not need to change Python code to tune a flight.

| Section | What to change |
| --- | --- |
| `rocket` | Diameter, dry mass, drag coefficient |
| `motor.file` | Path to a RASP `.eng` thrust curve |
| `sensors` | Simulated noise levels |
| `estimation` | Kalman process and measurement noise |
| `flight` | Launch, burnout, apogee and landing thresholds and debounce times |
| `recovery` | Main deploy altitude, backup timers, arming, continuity |
| `parachutes` | Drogue and main diameter and Cd |
| `stability` | Nose, fin and CG geometry |

The included motor file is **example data**: a synthetic H-class curve (about 232 N·s), not a certified motor measurement. Replace it with the curve for the motor you will fly, for example from [ThrustCurve.org](https://www.thrustcurve.org).

## Detection and interlocks

- **Launch:** inertial acceleration above `launch_accel_mps2`, held for `launch_debounce_s`, and only when armed.
- **Burnout:** acceleration falls below `burnout_accel_mps2` after a minimum boost time.
- **Apogee:** estimated velocity changes sign and stays there, **and** barometric altitude has dropped by `baro_drop_m` from its maximum. If that confirmation never comes, `apogee_backup_s` forces the transition.
- **Landing:** low altitude and low speed, held for `landed_debounce_s`.

Recovery interlocks:

- Arming is required.
- No firing on the pad.
- No firing during boost.
- The main deploys at or below `main_deploy_altitude_m` while descending.
- Backup timers for drogue and main.
- Each channel fires at most once.
- Continuity is checked at arming and logged; an open channel is not fired.

## Safety notes

- Simulation only. No hardware pyro driver is included.
- For a first or certification flight, use a commercial dual-deploy altimeter as the primary recovery system. A DIY computer can log alongside it.
- Ground-test ejection charges and confirm continuity before flight.
- Keep an external arming switch that removes pyro power until the rocket is on the pad.
- Check passive stability with the motor and recovery gear installed, and follow club and range rules.

## Roadmap

- Drivers for a BMP388 or MS5611 barometer and an ICM-42688 or BNO085 IMU.
- Tilt compensation so axial acceleration is projected onto the vertical.
- Replay of logged flights through the same flight computer.
- Optional GPS logging on hardware, and 868 MHz telemetry suitable for Europe.
- Hardware-in-the-loop tests on a Raspberry Pi Pico or similar board.
- Redundant altimeter comparison.

## License

MIT. See [LICENSE](LICENSE).
