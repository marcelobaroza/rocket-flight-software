# Contributing

Thanks for helping improve this flight software.

## Setup

```bash
python -m venv .venv
source .venv/bin/activate
pip install -e ".[dev]"
```

## Checks

Run these before opening a pull request:

```bash
ruff check .
ruff format --check .
pytest -q
```

## Guidelines

- Keep modules small and depend on the sensor and pyro interfaces, not on hardware drivers.
- Put tunable numbers in `config/flight_config.yaml`, not in code.
- Add or update tests for any change to phase detection, estimation or recovery interlocks.
- Do not add active guidance, thrust vectoring or canard control. Passive stability only is a deliberate scope choice.
- Pyro code in this repository is simulated. Any hardware driver must default to off and must go through the recovery interlocks.
- This software is for simulation and development. It is not a certified flight computer.
