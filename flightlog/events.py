"""Event log for phase changes, deployment decisions and continuity checks."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Event:
    """One logged event."""

    time_s: float
    kind: str
    message: str


class EventLog:
    """In-memory event list that can be written to a text file."""

    def __init__(self) -> None:
        self.events: list[Event] = []

    def record(self, time_s: float, kind: str, message: str) -> Event:
        """Add an event and return it."""
        event = Event(time_s, kind, message)
        self.events.append(event)
        return event

    def write(self, path: str | Path) -> None:
        """Write events as lines: time, kind, message."""
        target = Path(path)
        target.parent.mkdir(parents=True, exist_ok=True)
        with target.open("w", encoding="utf-8") as handle:
            for event in self.events:
                handle.write(
                    f"{event.time_s:8.3f}  {event.kind:<12}  {event.message}\n"
                )

    def of_kind(self, kind: str) -> list[Event]:
        """Return events of one kind."""
        return [event for event in self.events if event.kind == kind]
