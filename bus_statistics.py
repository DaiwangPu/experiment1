"""Per-bus reporting for the J2 bus-lane control experiment."""

import csv
from dataclasses import dataclass, field
from typing import Optional


CSV_FIELDS = (
    "bus_id",
    "bus_departure_s",
    "reference_arrival_s",
    "reference_phase",
    "green_window_start_s",
    "green_window_end_s",
    "cav_deadline_s",
    "theoretical_cav_capacity",
    "actual_count_start_s",
    "actual_bus_crossing_s",
    "actual_cav_passed",
    "cleared_cav_count",
    "status",
)


@dataclass
class BusObservation:
    departure: float
    reference: float
    phase: str
    green_start: float
    green_end: float
    deadline: float
    capacity: int
    count_start: Optional[float] = None
    crossing: Optional[float] = None
    actual_cav_count: Optional[int] = None
    cleared_cavs: set = field(default_factory=set)


class BusStatistics:
    def __init__(self):
        self.buses = {}
        self.cav_crossings = []
        self.last_bus_crossing = None

    def add_bus(self, vehicle_id, departure, reference, signal):
        green_start, green_end = signal.green_at_or_before(reference)
        self.buses[vehicle_id] = BusObservation(
            departure,
            reference,
            "green" if signal.is_green(reference) else "red_or_yellow",
            green_start,
            green_end,
            signal.clearance_deadline(reference),
            signal.theoretical_cav_capacity(reference),
        )

    def record_cav_crossing(self, vehicle_id, now):
        self.cav_crossings.append((vehicle_id, now))

    def record_bus_crossing(self, vehicle_id, now):
        bus = self.buses[vehicle_id]
        if bus.crossing is not None:
            return

        start = max(bus.green_start, bus.departure)
        previous = self.last_bus_crossing
        bus.count_start = max(start, previous) if previous is not None else start
        bus.crossing = now
        bus.actual_cav_count = len({
            cav_id for cav_id, crossing in self.cav_crossings
            if bus.count_start <= crossing < now and (previous is None or crossing > previous)
        })
        # A crossing before this bus cannot also be assigned to the next bus.
        self.cav_crossings.clear()
        self.last_bus_crossing = now

    def record_clearance(self, vehicle_id, protected_buses):
        for bus_id in protected_buses:
            self.buses[bus_id].cleared_cavs.add(vehicle_id)

    def write_csv(self, path):
        def seconds(value):
            return "" if value is None else f"{value:.2f}"

        with path.open("w", encoding="utf-8", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(CSV_FIELDS)
            for bus_id, bus in self.buses.items():
                writer.writerow((
                    bus_id,
                    seconds(bus.departure),
                    seconds(bus.reference),
                    bus.phase,
                    seconds(bus.green_start),
                    seconds(bus.green_end),
                    seconds(bus.deadline),
                    bus.capacity,
                    seconds(bus.count_start),
                    seconds(bus.crossing),
                    bus.actual_cav_count,
                    len(bus.cleared_cavs),
                    "crossed" if bus.crossing is not None else "not_crossed",
                ))
