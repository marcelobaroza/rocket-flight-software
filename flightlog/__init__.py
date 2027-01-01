"""Flight data and event logging.

Named flightlog so it does not shadow the Python standard library logging module.
"""

from flightlog.csv_logger import CsvFlightLogger
from flightlog.events import EventLog

__all__ = ["CsvFlightLogger", "EventLog"]
