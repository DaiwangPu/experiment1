import os
import sys
from bisect import bisect_left, bisect_right
from pathlib import Path

if "SUMO_HOME" in os.environ:
    sys.path.insert(0, str(Path(os.environ["SUMO_HOME"]) / "tools"))

import traci
from sumolib import checkBinary
from traci.constants import LCA_LEFT, LCA_RIGHT

CONFIG_PATH = Path(__file__).resolve().parent / "sumo_files" / "shiyan1.sumocfg"
CONTROLLED_LANE = "E0_1"
BUS_LANE = "E0_0"
CAV_CLASS = "custom1"
TRACI_LANE_CHANGE_MODE = 512
MIN_BUS_GAP_METERS = 200.0
BUS_CLEARANCE_DISTANCE_METERS = 200.0
# TraCI lane-change safety bits 8 and 9: require safe gaps without adapting speed.
TRACI_NO_SPEED_ADAPTATION = 0b11 << 8


def can_borrow_bus_lane(cav_position, bus_positions):
    """Use front positions along E0 and the closest bus at or behind the CAV."""
    following_index = bisect_right(bus_positions, cav_position) - 1
    return (
        following_index < 0
        or cav_position - bus_positions[following_index] > MIN_BUS_GAP_METERS
    )


def needs_bus_lane_clearance(cav_position, bus_positions):
    """Check for a bus strictly behind the CAV and within the clearance distance."""
    following_index = bisect_left(bus_positions, cav_position) - 1
    return (
        following_index >= 0
        and cav_position - bus_positions[following_index]
        <= BUS_CLEARANCE_DISTANCE_METERS
    )


def run_simulation():
    cav_ids = set()
    bus_ids = set()
    saved_modes = {}
    end_time = traci.simulation.getEndTime()

    while traci.simulation.getTime() < end_time:
        traci.simulationStep()

        arrived_ids = traci.simulation.getArrivedIDList()
        cav_ids.difference_update(arrived_ids)
        bus_ids.difference_update(arrived_ids)
        for vehicle_id in traci.simulation.getDepartedIDList():
            vehicle_class = traci.vehicle.getVehicleClass(vehicle_id)
            if vehicle_class == CAV_CLASS:
                cav_ids.add(vehicle_id)
            elif vehicle_class == "bus":
                bus_ids.add(vehicle_id)

        managed_lanes = {
            vehicle_id: CONTROLLED_LANE
            for vehicle_id in traci.lane.getLastStepVehicleIDs(CONTROLLED_LANE)
            if vehicle_id in cav_ids
        }
        bus_lane_vehicles = traci.lane.getLastStepVehicleIDs(BUS_LANE)
        bus_positions = sorted(
            traci.vehicle.getLanePosition(vehicle_id)
            for vehicle_id in bus_lane_vehicles
            if vehicle_id in bus_ids
        )
        if bus_positions:
            for vehicle_id in bus_lane_vehicles:
                if vehicle_id in cav_ids and needs_bus_lane_clearance(
                    traci.vehicle.getLanePosition(vehicle_id), bus_positions
                ):
                    managed_lanes[vehicle_id] = BUS_LANE

        for vehicle_id in saved_modes.keys() - managed_lanes.keys():
            original_mode, _ = saved_modes.pop(vehicle_id)
            if vehicle_id in cav_ids:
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
                # Re-evaluate at the next step if a safe change was unavailable.
                traci.vehicle.changeLane(vehicle_id, 1, 0)
                continue
            if previous_lane != CONTROLLED_LANE:
                # Read intents only after a step under control on E0_1.
                continue

            right_intent, _ = traci.vehicle.getLaneChangeState(vehicle_id, -1)
            if right_intent & LCA_RIGHT:
                cav_position = traci.vehicle.getLanePosition(vehicle_id)
                if can_borrow_bus_lane(cav_position, bus_positions):
                    # Duration zero limits this authorization to the next step.
                    traci.vehicle.changeLane(vehicle_id, 0, 0)
                    continue

            left_intent, _ = traci.vehicle.getLaneChangeState(vehicle_id, 1)
            if left_intent & LCA_LEFT:
                traci.vehicle.changeLane(vehicle_id, 2, 0)


def main():
    traci.start([checkBinary("sumo"), "-c", str(CONFIG_PATH), "--no-step-log", "true"])
    try:
        run_simulation()
    finally:
        traci.close()


if __name__ == "__main__":
    main()
