"""CSV flight data logger."""

from __future__ import annotations

import csv
from pathlib import Path
from typing import Any, Self


class CsvFlightLogger:
    """Append flight samples to a CSV file.

    The header is written from the keys of the first sample, so callers decide
    which columns are recorded.
    """

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._file = self.path.open("w", newline="", encoding="utf-8")
        self._writer: csv.DictWriter[str] | None = None
        self.rows_written = 0

    def write(self, sample: dict[str, Any]) -> None:
        """Write one sample."""
        if self._writer is None:
            self._writer = csv.DictWriter(self._file, fieldnames=list(sample.keys()))
            self._writer.writeheader()
        self._writer.writerow(sample)
        self.rows_written += 1

    def close(self) -> None:
        """Flush and close the file."""
        self._file.close()

    def __enter__(self) -> Self:
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()
