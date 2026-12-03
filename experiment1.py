import os
import sys
from collections import Counter
from pathlib import Path

if "SUMO_HOME" in os.environ:
    sys.path.insert(0, str(Path(os.environ["SUMO_HOME"]) / "tools"))

import traci
from sumolib import checkBinary
from traci.constants import LCA_LEFT, LCA_RIGHT

from bus_statistics import BusStatistics
from signal_policy import (
    BUS_STOP_APPROACH_ALLOWANCE_SECONDS,
    ApproachVehicle,
    SignalPlan,
    can_borrow,
    find_conflicts,
    travel_time,
)

CONFIG_PATH = Path(__file__).resolve().parent / "sumo_files" / "shiyan1.sumocfg"
JUNCTION = "J2"
CONTROLLED_LANE = "E0_1"
BUS_LANE = "E0_0"
SIGNAL_APPROACH_LANE = "E1_0"
SIGNAL_EXIT_LANE = "E2_0"
CAV_CLASS = "custom1"
TRACI_LANE_CHANGE_MODE = 512
# Keep native lane-change options and require safe gaps without adapting speed.
TRACI_NO_SPEED_ADAPTATION = 0b11 << 8


def read_signal_plan():
    links = traci.trafficlight.getControlledLinks(JUNCTION)
    link_index, internal_lane = next(
        (index, via)
        for index, connections in enumerate(links)
        for source, target, via in connections
        if source == SIGNAL_APPROACH_LANE and target == SIGNAL_EXIT_LANE
    )
    program = traci.trafficlight.getProgram(JUNCTION)
    logic = next(
        logic
        for logic in traci.trafficlight.getAllProgramLogics(JUNCTION)
        if logic.programID == program
    )
    if logic.type != 0:
        raise ValueError(f"{JUNCTION} requires fixed signal timing for this prediction.")

    greens = []
    period = 0.0
    for phase in logic.phases:
        end = period + phase.duration
        if phase.state[link_index] in "Gg":
            if greens and greens[-1][1] == period:
                greens[-1] = (greens[-1][0], end)
            else:
                greens.append((period, end))
        period = end
    if not greens:
        raise ValueError(f"{JUNCTION} has no green phase for {SIGNAL_APPROACH_LANE}.")

    phase_index = traci.trafficlight.getPhase(JUNCTION)
    phase_end_offset = sum(phase.duration for phase in logic.phases[:phase_index + 1])
    cycle_start = traci.trafficlight.getNextSwitch(JUNCTION) - phase_end_offset
    return SignalPlan(cycle_start, period, tuple(greens)), internal_lane


def reference_bus_arrival(vehicle_id, now, speed_limit):
    """Estimate and fix the bus's unimpeded stop-line arrival at insertion."""
    distance = next(
        distance for junction, _, distance, _ in traci.vehicle.getNextTLS(vehicle_id)
        if junction == JUNCTION
    )
    speed = traci.vehicle.getSpeed(vehicle_id)
    accel = traci.vehicle.getAccel(vehicle_id)
    decel = traci.vehicle.getDecel(vehicle_id)

    for stop in traci.vehicle.getStops(vehicle_id):
        if stop.lane == BUS_LANE:
            to_stop = max(0.0, stop.endPos - traci.vehicle.getLanePosition(vehicle_id))
            return (
                now + travel_time(to_stop, speed, speed_limit, accel, decel)
                + BUS_STOP_APPROACH_ALLOWANCE_SECONDS + max(0.0, stop.duration)
                + travel_time(max(0.0, distance - to_stop), 0.0, speed_limit, accel)
            )
    return now + travel_time(distance, speed, speed_limit, accel)


def cav_approach(vehicle_id, lane, now, lane_ends, speed_limits, acceleration):
    distance = max(0.0, lane_ends[lane] - traci.vehicle.getLanePosition(vehicle_id))
    return ApproachVehicle(
        vehicle_id,
        distance,
        now + travel_time(
            distance, traci.vehicle.getSpeed(vehicle_id), speed_limits[vehicle_id], acceleration
        ),
        can_clear=lane == BUS_LANE,
    )


def run_simulation(bus_statistics=None):
    if bus_statistics is None:
        bus_statistics = BusStatistics()
    cav_speeds = {}
    bus_arrivals = {}
    saved_modes = {}
    pending_clearances = {}
    previous_downstream_ids = set()
    results = Counter()
    signal, internal_lane = read_signal_plan()
    end_time = traci.simulation.getEndTime()
    approach_length = traci.lane.getLength(SIGNAL_APPROACH_LANE)
    lane_ends = {
        BUS_LANE: traci.lane.getLength(BUS_LANE) + approach_length,
        CONTROLLED_LANE: traci.lane.getLength(CONTROLLED_LANE) + approach_length,
        SIGNAL_APPROACH_LANE: approach_length,
    }
    cav_accel = traci.vehicletype.getAccel("CAV")

    while traci.simulation.getTime() < end_time:
        traci.simulationStep()
        now = traci.simulation.getTime()

        for vehicle_id in traci.simulation.getArrivedIDList():
            cav_speeds.pop(vehicle_id, None)
            bus_arrivals.pop(vehicle_id, None)
        for vehicle_id in traci.simulation.getDepartedIDList():
            vehicle_class = traci.vehicle.getVehicleClass(vehicle_id)
            if vehicle_class == CAV_CLASS:
                cav_speeds[vehicle_id] = traci.vehicle.getAllowedSpeed(vehicle_id)
            elif vehicle_class == "bus":
                speed_limit = traci.vehicle.getAllowedSpeed(vehicle_id)
                reference = reference_bus_arrival(vehicle_id, now, speed_limit)
                bus_arrivals[vehicle_id] = reference, speed_limit
                bus_statistics.add_bus(vehicle_id, now, reference, signal)

        social_lane_ids = traci.lane.getLastStepVehicleIDs(CONTROLLED_LANE)
        bus_lane_ids = traci.lane.getLastStepVehicleIDs(BUS_LANE)
        downstream_ids = traci.lane.getLastStepVehicleIDs(SIGNAL_APPROACH_LANE)
        # A vehicle can cross the short internal link within one step.
        departed_approach = previous_downstream_ids.difference(downstream_ids)
        previous_downstream_ids = set(downstream_ids)
        if departed_approach:
            crossed = departed_approach.intersection(
                traci.lane.getLastStepVehicleIDs(internal_lane)
            )
            crossed.update(departed_approach.intersection(
                traci.lane.getLastStepVehicleIDs(SIGNAL_EXIT_LANE)
            ))
            for vehicle_id in crossed:
                if vehicle_id in bus_arrivals:
                    bus_statistics.record_bus_crossing(vehicle_id, now)
                elif vehicle_id in cav_speeds:
                    bus_statistics.record_cav_crossing(vehicle_id, now)

        for vehicle_id, protected_buses in pending_clearances.items():
            if vehicle_id in social_lane_ids:
                results["clearance_succeeded"] += 1
                bus_statistics.record_clearance(vehicle_id, protected_buses)
            elif vehicle_id in bus_lane_ids:
                results["clearance_still_in_bus_lane"] += 1
            else:
                results["clearance_left_control_area"] += 1
        pending_clearances.clear()

        if now >= end_time:
            break

        bus_lane_traffic = [(vehicle_id, BUS_LANE) for vehicle_id in bus_lane_ids]
        bus_lane_traffic.extend(
            (vehicle_id, SIGNAL_APPROACH_LANE) for vehicle_id in downstream_ids
        )
        approach = []
        for vehicle_id, lane in bus_lane_traffic:
            if vehicle_id in bus_arrivals:
                reference, speed_limit = bus_arrivals[vehicle_id]
                distance = max(0.0, lane_ends[lane] - traci.vehicle.getLanePosition(vehicle_id))
                remaining_stop = sum(
                    max(0.0, stop.duration)
                    for stop in traci.vehicle.getStops(vehicle_id, 1)
                    if stop.lane == BUS_LANE
                ) if lane == BUS_LANE else 0.0
                # A bus can itself be in the way of a later bus. Estimate its
                # current availability for FIFO without moving its own deadline.
                ready = max(reference, now + distance / speed_limit + remaining_stop)
                approach.append(ApproachVehicle(vehicle_id, distance, ready, reference))
        if approach:
            approach.extend(
                cav_approach(vehicle_id, lane, now, lane_ends, cav_speeds, cav_accel)
                for vehicle_id, lane in bus_lane_traffic
                if vehicle_id in cav_speeds
            )

        managed_lanes = {
            vehicle_id: CONTROLLED_LANE
            for vehicle_id in social_lane_ids
            if vehicle_id in cav_speeds
        }
        # The projected removals are for clearance planning only. Admissions
        # below still use the actual lane contents until a vehicle leaves.
        clearance_plan = find_conflicts(signal, approach, plan_clearance=True)
        for vehicle_id in clearance_plan:
            if vehicle_id in bus_lane_ids:
                managed_lanes[vehicle_id] = BUS_LANE
            else:
                results["conflicts_beyond_clearance_area_steps"] += 1

        for vehicle_id in saved_modes.keys() - managed_lanes.keys():
            original_mode, _ = saved_modes.pop(vehicle_id)
            if vehicle_id in cav_speeds:
                traci.vehicle.setLaneChangeMode(vehicle_id, original_mode)

        for vehicle_id, lane in managed_lanes.items():
            original_mode, previous_lane = saved_modes.get(vehicle_id, (None, None))
            if previous_lane != lane:
                if original_mode is None:
                    original_mode = traci.vehicle.getLaneChangeMode(vehicle_id)
                mode = (
                    TRACI_LANE_CHANGE_MODE
                    if lane == CONTROLLED_LANE
                    else original_mode | TRACI_NO_SPEED_ADAPTATION
                )
                traci.vehicle.setLaneChangeMode(vehicle_id, mode)
                saved_modes[vehicle_id] = (original_mode, lane)

            if lane == BUS_LANE:
                traci.vehicle.changeLane(vehicle_id, 1, 0)
                pending_clearances[vehicle_id] = clearance_plan[vehicle_id]
                continue
            if previous_lane != CONTROLLED_LANE:
                # Read intents only after a step under control on E0_1.
                continue

            right_intent, _ = traci.vehicle.getLaneChangeState(vehicle_id, -1)
            if right_intent & LCA_RIGHT:
                candidate = cav_approach(
                    vehicle_id, CONTROLLED_LANE, now, lane_ends, cav_speeds, cav_accel
                )
                if can_borrow(signal, approach, candidate):
                    traci.vehicle.changeLane(vehicle_id, 0, 0)
                    # Reserve this slot for the remainder of this step.
                    approach.append(candidate)
                    results["borrow_approved"] += 1
                    continue
                results["borrow_denied"] += 1

            left_intent, _ = traci.vehicle.getLaneChangeState(vehicle_id, 1)
            if left_intent & LCA_LEFT:
                traci.vehicle.changeLane(vehicle_id, 2, 0)

    return results


def main():
    output_path = CONFIG_PATH.parent.parent / "sumo_outputs" / "shiyan1.bus_stats.csv"
    bus_statistics = BusStatistics()
    traci.start([checkBinary("sumo-gui"), "-c", str(CONFIG_PATH), "--no-step-log", "true"])
    try:
        results = run_simulation(bus_statistics)
        print("Control totals (simulation-step decisions):", dict(results))
    finally:
        try:
            bus_statistics.write_csv(output_path)
            print(f"Per-bus statistics: {output_path}")
        finally:
            traci.close()


if __name__ == "__main__":
    main()
