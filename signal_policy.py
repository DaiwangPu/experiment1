"""Predict J2 passage times for the bus-lane admission and clearance rules."""

from dataclasses import dataclass
from math import floor, sqrt
from typing import Optional

QUEUE_STARTUP_SECONDS = 1.5
DISCHARGE_HEADWAY_SECONDS = 3.0
BUS_FOLLOWING_HEADWAY_SECONDS = 2.5
GREEN_END_MARGIN_SECONDS = 0.5
# Preliminary IDM stop-approach allowance for this corridor, based on a no-sharing run.
BUS_STOP_APPROACH_ALLOWANCE_SECONDS = 7.0


@dataclass(frozen=True)
class SignalPlan:
    cycle_start: float
    cycle_length: float
    green_intervals: tuple

    def green_at_or_after(self, time):
        cycle = self._cycle_at(time)
        for start, end in self.green_intervals:
            if time < cycle + end:
                return cycle + start, cycle + end
        start, end = self.green_intervals[0]
        return cycle + self.cycle_length + start, cycle + self.cycle_length + end

    def _cycle_at(self, time):
        return self.cycle_start + floor(
            (time - self.cycle_start) / self.cycle_length
        ) * self.cycle_length

    def is_green(self, time):
        start, _ = self.green_at_or_after(time)
        return time >= start

    def green_at_or_before(self, time):
        cycle = self._cycle_at(time)
        for start, end in reversed(self.green_intervals):
            if cycle + start <= time:
                return cycle + start, cycle + end
        start, end = self.green_intervals[-1]
        return cycle - self.cycle_length + start, cycle - self.cycle_length + end

    def clearance_deadline(self, bus_arrival):
        _, green_end = self.green_at_or_before(bus_arrival)
        if bus_arrival < green_end:
            return bus_arrival - BUS_FOLLOWING_HEADWAY_SECONDS

        # Reserve the beginning of the next green for the bus.
        return green_end - GREEN_END_MARGIN_SECONDS

    def theoretical_cav_capacity(self, bus_arrival):
        """Count saturated queue slots in this bus's corresponding green."""
        green_start, green_end = self.green_at_or_before(bus_arrival)
        deadline = self.clearance_deadline(bus_arrival)
        first_crossing = green_start + QUEUE_STARTUP_SECONDS
        slots = 0
        crossing = first_crossing
        while crossing <= deadline and crossing + GREEN_END_MARGIN_SECONDS < green_end:
            slots += 1
            crossing = first_crossing + slots * DISCHARGE_HEADWAY_SECONDS
        return slots

    def crossing_time(self, earliest):
        # Yellow is closed in the prediction. A vehicle held through a closure
        # can start discharging only after the startup allowance.
        green_start, _ = self.green_at_or_after(earliest + GREEN_END_MARGIN_SECONDS)
        return earliest if earliest >= green_start else green_start + QUEUE_STARTUP_SECONDS


@dataclass(frozen=True)
class ApproachVehicle:
    vehicle_id: str
    distance: float
    ready_time: float
    bus_reference: Optional[float] = None
    can_clear: bool = False


def find_conflicts(signal, vehicles, plan_clearance=False):
    """Return CAVs forecast to occupy a bus slot and the buses affected."""
    ordered = sorted(
        vehicles,
        key=lambda vehicle: (vehicle.distance, vehicle.bus_reference is not None),
    )
    buses = [vehicle for vehicle in ordered if vehicle.bus_reference is not None]
    deadlines = {
        bus.vehicle_id: signal.clearance_deadline(bus.bus_reference) for bus in buses
    }
    conflicts = {}
    last_crossing = float("-inf")

    for vehicle in ordered:
        crossing = signal.crossing_time(
            max(vehicle.ready_time, last_crossing + DISCHARGE_HEADWAY_SECONDS)
        )
        if vehicle.bus_reference is None:
            affected_buses = {
                bus.vehicle_id
                for bus in buses
                if bus.distance >= vehicle.distance
                and crossing > deadlines[bus.vehicle_id]
            }
            if affected_buses:
                conflicts[vehicle.vehicle_id] = affected_buses
                if plan_clearance and vehicle.can_clear:
                    # Only in the clearance plan, test the rest of the queue
                    # after this vehicle has been selected for removal.
                    continue
        last_crossing = crossing

    return conflicts


def can_borrow(signal, vehicles, candidate):
    following_buses = {
        bus.vehicle_id: bus.bus_reference
        for bus in vehicles
        if bus.bus_reference is not None and bus.distance >= candidate.distance
    }
    if not following_buses:
        return True

    conflicts = find_conflicts(signal, [*vehicles, candidate])
    if candidate.vehicle_id in conflicts:
        return False
    green_buses = {
        bus_id for bus_id, reference in following_buses.items() if signal.is_green(reference)
    }
    if any(green_buses.intersection(buses) for buses in conflicts.values()):
        return False

    # For a red arrival, an early CAV can pass if it does not turn another
    # vehicle that could have cleared before this red into a new conflict.
    relevant_conflicts = {
        vehicle_id: buses.intersection(following_buses)
        for vehicle_id, buses in conflicts.items()
        if buses.intersection(following_buses)
    }
    if not relevant_conflicts:
        return True
    original_conflicts = find_conflicts(signal, vehicles)
    return all(
        buses <= original_conflicts.get(vehicle_id, set())
        for vehicle_id, buses in relevant_conflicts.items()
    )


def travel_time(distance, speed, speed_limit, acceleration, stop_deceleration=None):
    """Estimate unconstrained travel with acceleration and optional braking to rest."""
    if distance <= 0:
        return 0.0
    peak_speed = speed_limit
    if stop_deceleration is not None:
        peak_speed = min(
            peak_speed,
            sqrt(
                (2 * acceleration * stop_deceleration * distance
                 + stop_deceleration * speed**2)
                / (acceleration + stop_deceleration)
            ),
        )
    initial_speed = min(speed, peak_speed)
    acceleration_time = (peak_speed - initial_speed) / acceleration
    acceleration_distance = (initial_speed + peak_speed) * acceleration_time / 2
    if acceleration_distance >= distance:
        final_speed = sqrt(initial_speed**2 + 2 * acceleration * distance)
        return 2 * distance / (initial_speed + final_speed)

    braking_time = 0.0 if stop_deceleration is None else peak_speed / stop_deceleration
    cruising_distance = max(
        0.0, distance - acceleration_distance - peak_speed * braking_time / 2
    )
    return acceleration_time + cruising_distance / peak_speed + braking_time
