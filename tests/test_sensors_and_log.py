"""Sensor atmosphere conversion and logging."""

from flightlog.csv_logger import CsvFlightLogger
from flightlog.events import EventLog
from sensors.atmosphere import altitude_from_pressure, pressure_at_altitude


def test_pressure_altitude_round_trip() -> None:
    pressure = pressure_at_altitude(500.0, 101325.0)
    altitude = altitude_from_pressure(pressure, 101325.0)
    assert abs(altitude - 500.0) < 0.5


def test_csv_and_event_logs(tmp_path) -> None:
    csv_path = tmp_path / "flight.csv"
    with CsvFlightLogger(csv_path) as logger:
        logger.write({"time_s": 0.0, "phase": "PAD/ARMED"})
        logger.write({"time_s": 0.1, "phase": "BOOST"})
    lines = csv_path.read_text(encoding="utf-8").strip().splitlines()
    assert lines[0] == "time_s,phase"
    assert len(lines) == 3

    events = EventLog()
    events.record(1.0, "phase", "PAD/ARMED -> BOOST")
    path = tmp_path / "events.log"
    events.write(path)
    assert "BOOST" in path.read_text(encoding="utf-8")
