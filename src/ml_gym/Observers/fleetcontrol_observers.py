from __future__ import annotations
import logging
from typing import TYPE_CHECKING, Optional, Dict, List, Any

if TYPE_CHECKING:
    from src.fleetctrl.FleetControlBase import FleetControlBase
    from src.simulation.Vehicles import SimulationVehicle
    from src.fleetctrl.planning.VehiclePlan import VehiclePlan

LOG = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# Field getter tables
# Each getter signature:
#   VEH:  (enc, veh_obj, vehicle_plan, sim_time) -> value
#   LEG:  (leg,) -> value
#   STOP: (ps, sim_time) -> value
# ---------------------------------------------------------------------------

class FieldGetters:
    """Lookup tables of field-name → getter lambda for vehicle, leg, and stop objects.

    Getter signatures:
        VEH:  (enc, veh_obj, vehicle_plan, sim_time) -> value
                enc         -- FleetStateObserver instance (needed for nested encode helpers)
                veh_obj     -- SimulationVehicle
                vehicle_plan-- VehiclePlan assigned to this vehicle
                sim_time    -- current simulation time (seconds)
        LEG:  (leg,) -> value
                leg         -- VehicleRouteLeg
        STOP: (ps, sim_time) -> value
                ps          -- PlanStop
                sim_time    -- current simulation time (seconds)
    """

    VEH: Dict[str, Any] = {
        # --- identity ---
        "vid":                    lambda enc, v, p, t: v.vid,                  # int   unique vehicle ID
        "op_id":                  lambda enc, v, p, t: v.op_id,                # int   operator index this vehicle belongs to
        "veh_type":               lambda enc, v, p, t: v.veh_type,             # str   vehicle type label (e.g. "sedan", "van")

        # --- operational state ---
        "status":                 lambda enc, v, p, t: v.status.display_name,  # str   human-readable status (e.g. "idle", "driving")
        "status_value":           lambda enc, v, p, t: v.status.value,         # int   integer enum value of the status

        # --- location ---
        "pos":                    lambda enc, v, p, t: list(v.pos) if v.pos else None,
        # list[node_index, edge_index, rel_pos] | None
        #   node_index (int)   -- road network node the vehicle is at or heading to
        #   edge_index (int)   -- road segment index (-1 if the vehicle is on a node)
        #   rel_pos    (float) -- relative position along the edge [0.0, 1.0]

        # --- battery / range (electric vehicles only) ---
        "soc":                    lambda enc, v, p, t: v.soc,                  # float | None  state of charge [0.0, 1.0]
        "battery_size":           lambda enc, v, p, t: v.battery_size,         # float | None  total battery capacity (kWh)
        "range":                  lambda enc, v, p, t: v.range,                # float | None  estimated remaining range (metres)

        # --- passenger load ---
        "n_pax":                  lambda enc, v, p, t: len(v.pax),             # int   number of passengers currently on board
        "max_pax":                lambda enc, v, p, t: v.max_pax,              # int   maximum seating capacity
        "pax_rids":               lambda enc, v, p, t: [pax.get_rid_struct() for pax in v.pax],
        # list[rid_struct]  request ID structs of all on-board passengers

        # --- current-leg snapshot (cl_*) ------------------------------------------
        # These fields reflect the state at the start of the vehicle's current leg
        # and are updated each time the vehicle begins a new leg.
        "cl_start_time":          lambda enc, v, p, t: v.cl_start_time,        # float  sim time when the current leg started (seconds)
        "cl_start_pos":           lambda enc, v, p, t: list(v.cl_start_pos) if v.cl_start_pos else None,
        # list | None  position [node, edge, rel_pos] at the start of the current leg
        "cl_start_soc":           lambda enc, v, p, t: v.cl_start_soc,         # float | None  SoC at the start of the current leg
        "cl_driven_distance":     lambda enc, v, p, t: v.cl_driven_distance,   # float  distance driven so far in the current leg (metres)
        "cl_remaining_time":      lambda enc, v, p, t: v.cl_remaining_time,    # float  estimated remaining travel time in the current leg (seconds)
        "cl_remaining_route_len": lambda enc, v, p, t: len(v.cl_remaining_route) if v.cl_remaining_route else 0,
        # int  number of nodes left in the current leg's path
        "cl_remaining_route":     lambda enc, v, p, t: v.cl_remaining_route if v.cl_remaining_route else [],
        # list[node_index]  remaining path nodes of the current leg
        "cl_locked":              lambda enc, v, p, t: v.cl_locked,            # bool  whether the current leg is locked (cannot be re-routed)

        # --- cumulative statistics ---
        "cumulative_distance":    lambda enc, v, p, t: v.cumulative_distance,  # float  total distance driven since simulation start (metres)

        # --- assigned route summary ---
        "n_assigned_legs":        lambda enc, v, p, t: len(v.assigned_route),  # int   total number of legs in the assigned route
        "assigned_route":         lambda enc, v, p, t: enc._encode_assigned_route(v),
        # list[list]  full leg details encoded via LEG getters (see FleetStateObserver._encode_assigned_route)

        # --- vehicle plan summary ---
        "n_plan_stops":           lambda enc, v, p, t: len(p.list_plan_stops), # int   number of stops in the current VehiclePlan
        "plan_stops":             lambda enc, v, p, t: enc._encode_plan_stops(p, t),
        # list[list]  full stop details encoded via STOP getters (see FleetStateObserver._encode_plan_stops)
    }

    LEG: Dict[str, Any] = {
        # --- state ---
        "status":              lambda leg: leg.status.display_name,  # str   leg status name (e.g. "driving", "boarding")
        "status_value":        lambda leg: leg.status.value,         # int   integer enum value of the leg status

        # --- routing ---
        "destination_pos":     lambda leg: list(leg.destination_pos) if leg.destination_pos else None,
        # list | None  target position [node_index, edge_index, rel_pos] for this leg
        "duration":            lambda leg: leg.duration,             # float  planned travel duration of this leg (seconds)
        "power":               lambda leg: leg.power,                # float  energy consumption rate (kW); negative for charging legs
        "route_len":           lambda leg: len(leg.route) if leg.route else 0,
        # int  number of nodes in the underlying path of this leg

        # --- timing constraints ---
        "earliest_start_time": lambda leg: leg.earliest_start_time,  # float | None  earliest allowed start time (seconds)
        "earliest_end_time":   lambda leg: leg.earliest_end_time,    # float | None  earliest allowed end time (seconds)

        # --- lock / execution state ---
        "locked":              lambda leg: leg.locked,               # bool  if True, the optimizer cannot modify this leg
        "started":             lambda leg: leg.started,              # bool  if True, the vehicle has already begun this leg

        # --- passengers ---
        "boarding_rids":       lambda leg: [rq.get_rid_struct() for rq in leg.rq_dict.get(1, [])],
        # list[rid_struct]  request IDs of passengers boarding at the end of this leg
        "alighting_rids":      lambda leg: [rq.get_rid_struct() for rq in leg.rq_dict.get(-1, [])],
        # list[rid_struct]  request IDs of passengers alighting at the end of this leg
    }

    STOP: Dict[str, Any] = {
        # --- location & type ---
        "pos":                        lambda ps, t: list(ps.get_pos()) if ps.get_pos() else None,
        # list | None  stop position [node_index, edge_index, rel_pos]
        "state":                      lambda ps, t: ps.get_state().name if ps.get_state() else None,
        # str | None  stop type name (e.g. "boarding_alighting", "charging", "repositioning")

        # --- passengers ---
        "boarding_rids":              lambda ps, t: ps.get_list_boarding_rids(),
        # list[rid_struct]  request IDs of passengers boarding at this stop
        "alighting_rids":             lambda ps, t: ps.get_list_alighting_rids(),
        # list[rid_struct]  request IDs of passengers alighting at this stop
        "change_nr_pax":              lambda ps, t: ps.get_change_nr_pax(),
        # int  net passenger change at this stop (boarding count minus alighting count)

        # --- planned timing ---
        "planned_arrival_time":       lambda ps, t: ps.get_planned_arrival_and_departure_time()[0],
        # float | None  planned arrival time at this stop (seconds)
        "planned_departure_time":     lambda ps, t: ps.get_planned_arrival_and_departure_time()[1],
        # float | None  planned departure time from this stop (seconds)
        "remaining_time_to_departure":lambda ps, t: round(ps.get_planned_arrival_and_departure_time()[1] - t, 1) if ps.get_planned_arrival_and_departure_time()[1] else None,
        # float | None  seconds remaining until planned departure relative to current sim_time

        # --- timing constraints ---
        "duration":                   lambda ps, t: ps.get_duration_and_earliest_departure()[0],
        # float  minimum dwell time at this stop (seconds)
        "earliest_departure":         lambda ps, t: ps.get_duration_and_earliest_departure()[1],
        # float | None  earliest time the vehicle is allowed to leave this stop (seconds)
        "earliest_start_time":        lambda ps, t: ps.get_earliest_start_time(),
        # float | None  earliest allowed arrival time at this stop (seconds)

        # --- lock state ---
        "locked":                     lambda ps, t: ps.is_locked(),
        # bool  if True, this stop cannot be modified or removed by the optimizer

        # --- charging (only relevant for charging stops) ---
        "charging_power":             lambda ps, t: ps.get_charging_power(),
        # float | None  charging rate at this stop (kW); None or 0 for non-charging stops
        "charging_task_id":           lambda ps, t: ps.get_charging_task_id(),
        # int | None  identifier of the charging task; None for non-charging stops
    }


# ---------------------------------------------------------------------------
# Detail presets
# ---------------------------------------------------------------------------

DETAIL_PRESETS: Dict[str, Dict[str, List[str]]] = {
    "mini": {
        "veh":  ["vid", "status", "pos", "soc", "n_pax", "max_pax"],
        "leg":  [],
        "stop": [],
    },
    "medium": {
        "veh":  ["vid", "op_id", "status", "status_value", "pos", "soc",
                 "n_pax", "max_pax", "pax_rids", "cl_driven_distance",
                 "cl_remaining_time", "n_assigned_legs"],
        "leg":  ["status", "destination_pos", "duration",
                 "boarding_rids", "alighting_rids", "route_len", "locked"],
        "stop": ["pos", "state", "boarding_rids", "alighting_rids",
                 "planned_arrival_time", "planned_departure_time", "locked"],
    },
    "max": {
        "veh":  list(FieldGetters.VEH.keys()),
        "leg":  list(FieldGetters.LEG.keys()),
        "stop": list(FieldGetters.STOP.keys()),
    },
}


# ---------------------------------------------------------------------------
# Observer class
# ---------------------------------------------------------------------------

class FleetStateObserver:
    """Collects fleet state observations.

    __init__ runs once (field resolution, getter list building).
    observe() is called every timestep — no dict lookups, no re-initialization.

    Usage::

        obs = FleetStateObserver(detail_level="mini", sim_start_time=..., sim_time_step=...)
        fp_ml_interface.register_observer(event, obs.observe)
    """

    def __init__(
        self,
        detail_level: str = "mini",
        custom_fields: Optional[Dict[str, List[str]]] = None,
        recording_interval: int = 1,
        sim_start_time: int = 0,
        sim_time_step: int = 1,
    ):
        # 1. Resolve field lists
        if detail_level == "custom":
            if custom_fields is None:
                raise ValueError("FleetStateObserver: custom_fields must be provided when detail_level='custom'")
            for key in ("veh", "leg", "stop"):
                if key not in custom_fields:
                    raise ValueError(f"FleetStateObserver: custom_fields must contain key '{key}'")
            self._veh_fields = list(custom_fields.get("veh", []))
            self._leg_fields = list(custom_fields.get("leg", []))
            self._stop_fields = list(custom_fields.get("stop", []))
        elif detail_level in DETAIL_PRESETS:
            preset = DETAIL_PRESETS[detail_level]
            self._veh_fields = list(preset["veh"])
            self._leg_fields = list(preset["leg"])
            self._stop_fields = list(preset["stop"])
        else:
            raise ValueError(f"FleetStateObserver: Unknown detail_level '{detail_level}'. Choose from {list(DETAIL_PRESETS)} or 'custom'.")

        # Validate field names
        for f in self._veh_fields:
            if f not in FieldGetters.VEH:
                raise ValueError(f"FleetStateObserver: Unknown vehicle field: '{f}'")
        for f in self._leg_fields:
            if f not in FieldGetters.LEG:
                raise ValueError(f"FleetStateObserver: Unknown leg field: '{f}'")
        for f in self._stop_fields:
            if f not in FieldGetters.STOP:
                raise ValueError(f"FleetStateObserver: Unknown stop field: '{f}'")

        # 2. Auto-inject container fields if sub-fields are requested
        if self._leg_fields and "assigned_route" not in self._veh_fields:
            self._veh_fields.append("assigned_route")
        if self._leg_fields and "n_assigned_legs" not in self._veh_fields:
            self._veh_fields.append("n_assigned_legs")
        if self._stop_fields and "plan_stops" not in self._veh_fields:
            self._veh_fields.append("plan_stops")
        if self._stop_fields and "n_plan_stops" not in self._veh_fields:
            self._veh_fields.append("n_plan_stops")

        # 3. Pre-resolve field names → getter functions (no per-call dict lookups)
        self._veh_getters  = [FieldGetters.VEH[f]  for f in self._veh_fields]
        self._leg_getters  = [FieldGetters.LEG[f]  for f in self._leg_fields]
        self._stop_getters = [FieldGetters.STOP[f] for f in self._stop_fields]

        # 4. Recording interval in seconds
        self._sim_start_time = sim_start_time
        self._recording_interval_seconds = recording_interval * sim_time_step

    # Nested encoding helpers — called by FieldGetters.VEH["assigned_route"] / ["plan_stops"]
    def _encode_assigned_route(self, veh_obj: SimulationVehicle) -> List[List]:
        return [[g(leg) for g in self._leg_getters] for leg in veh_obj.assigned_route]

    def _encode_plan_stops(self, vehicle_plan: VehiclePlan, sim_time: int) -> List[List]:
        return [[g(ps, sim_time) for g in self._stop_getters] for ps in vehicle_plan.list_plan_stops]

    def observe(self, fleetctrl: FleetControlBase) -> dict:
        sim_time = fleetctrl.sim_time

        # Interval gating
        if self._recording_interval_seconds > 0:
            if (sim_time - self._sim_start_time) % self._recording_interval_seconds != 0:
                return {}

        vehicle_rows = [
            [g(self, fleetctrl.sim_vehicles[vid], fleetctrl.veh_plans[vid], sim_time)
             for g in self._veh_getters]
            for vid in range(fleetctrl.nr_vehicles)
        ]

        return {
            "time": int(sim_time),
            "op_id": fleetctrl.op_id,
            "n_vehicles": fleetctrl.nr_vehicles,
            "columns": self._veh_fields,
            "leg_columns": self._leg_fields,
            "stop_columns": self._stop_fields,
            "vehicles": vehicle_rows,
        }


# ---------------------------------------------------------------------------
# Standalone observer functions (method-based API)
# ---------------------------------------------------------------------------
# Each function takes a FleetControlBase and returns a dict.
# Register any subset individually with:
#   fp_ml_interface.register_observer(event, observe_sim_time)
#   fp_ml_interface.register_observer(event, observe_vehicle_positions)
#   ...
# Results from all registered observers are merged via dict.update().
# ---------------------------------------------------------------------------

def observe_sim_time(fleetctrl: "FleetControlBase") -> dict:
    """Collect current simulation time and operator ID.

    Returns:
        sim_time (int): Current simulation time in seconds.
        op_id    (int): Operator index, used to distinguish fleets in multi-operator scenarios.

    Example::

        {"sim_time": 3600, "op_id": 0}
    """
    return {"sim_time": int(fleetctrl.sim_time), "op_id": fleetctrl.op_id}


def observe_vehicle_count(fleetctrl: "FleetControlBase") -> dict:
    """Collect the total number of vehicles managed by this operator.

    Returns:
        n_vehicles (int): Total number of vehicles in the fleet.

    Example::

        {"n_vehicles": 50}
    """
    return {"n_vehicles": fleetctrl.nr_vehicles}


def observe_vehicle_positions(fleetctrl: "FleetControlBase") -> dict:
    """Collect the current network position of every vehicle.

    Returns:
        vehicle_positions (dict[int, list | None]):
            vid → [node_index, edge_index, rel_pos], where:
                node_index (int):   Index of the road network node the vehicle is at or heading to.
                edge_index (int):   Index of the road segment the vehicle is currently on
                                    (-1 or None if the vehicle is exactly on a node).
                rel_pos    (float): Relative position along the edge (0.0 = start, 1.0 = end).
            None if the vehicle position is unknown.

    Example::

        {"vehicle_positions": {0: [142, 87, 0.34], 1: [200, -1, 0.0], 2: None}}
    """
    return {
        "vehicle_positions": {
            v.vid: list(v.pos) if v.pos else None
            for v in fleetctrl.sim_vehicles
        }
    }


def observe_vehicle_statuses(fleetctrl: "FleetControlBase") -> dict:
    """Collect the current operational status of every vehicle.

    Returns:
        vehicle_statuses (dict[int, str]):
            vid → status display name string. Possible values include:
                "idle"          - Vehicle is idle, waiting for an assignment.
                "driving"       - Vehicle is driving to a pickup or drop-off point.
                "boarding"      - Vehicle is stopped and waiting for passengers to board/alight.
                "charging"      - Vehicle is at a charging station.
                "repositioning" - Vehicle is executing a repositioning trip.

    Example::

        {"vehicle_statuses": {0: "idle", 1: "driving", 2: "boarding"}}
    """
    return {
        "vehicle_statuses": {
            v.vid: v.status.display_name
            for v in fleetctrl.sim_vehicles
        }
    }


def observe_vehicle_occupancy(fleetctrl: "FleetControlBase") -> dict:
    """Collect the current passenger load of every vehicle.

    Returns:
        vehicle_occupancy (dict[int, dict]):
            vid → {
                "n_pax"   (int): Number of passengers currently on board.
                "max_pax" (int): Maximum seating capacity of this vehicle type.
            }

    Example::

        {"vehicle_occupancy": {0: {"n_pax": 2, "max_pax": 4}, 1: {"n_pax": 0, "max_pax": 4}}}
    """
    return {
        "vehicle_occupancy": {
            v.vid: {"n_pax": len(v.pax), "max_pax": v.max_pax}
            for v in fleetctrl.sim_vehicles
        }
    }


def observe_vehicle_soc(fleetctrl: "FleetControlBase") -> dict:
    """Collect the state of charge (SoC) of every vehicle's battery.

    Returns:
        vehicle_soc (dict[int, float | None]):
            vid → SoC as a fraction in [0.0, 1.0].
            None if the vehicle is not electric (battery_size not set).

    Example::

        {"vehicle_soc": {0: 0.85, 1: 0.42, 2: None}}
    """
    return {
        "vehicle_soc": {
            v.vid: v.soc
            for v in fleetctrl.sim_vehicles
        }
    }


def observe_vehicle_route_lengths(fleetctrl: "FleetControlBase") -> dict:
    """Collect the number of assigned route legs for every vehicle.

    A route is composed of sequential legs, where each leg represents one continuous
    travel segment (e.g. deadhead to pickup, ride to drop-off). This function returns
    only the leg count; for full leg details see observe_assigned_routes().

    Returns:
        vehicle_route_lengths (dict[int, int]):
            vid → number of legs in the vehicle's assigned_route (0 means no current task).

    Example::

        {"vehicle_route_lengths": {0: 0, 1: 2, 2: 1}}
    """
    return {
        "vehicle_route_lengths": {
            v.vid: len(v.assigned_route)
            for v in fleetctrl.sim_vehicles
        }
    }


def observe_assigned_routes(fleetctrl: "FleetControlBase") -> dict:
    """Collect full leg-level details for every vehicle's assigned route.

    Each leg (VehicleRouteLeg) represents one travel segment and carries destination,
    timing, lock status, and passenger boarding/alighting info. Data is returned in
    columnar format (column names + row values) for easy DataFrame conversion.

    Returns:
        leg_columns (list[str]): Ordered list of field names, containing:
            "status"              - Leg status name (e.g. "driving").
            "status_value"        - Integer enum value of the status.
            "destination_pos"     - Target position [node, edge, rel_pos], or None.
            "duration"            - Planned travel duration of this leg (seconds).
            "power"               - Energy consumption rate (kW; negative for charging legs).
            "earliest_start_time" - Earliest allowed start time (seconds).
            "earliest_end_time"   - Earliest allowed end time (seconds).
            "locked"              - Whether this leg is locked (bool); locked legs cannot
                                    be modified by the optimizer.
            "started"             - Whether execution of this leg has already begun (bool).
            "boarding_rids"       - List of request IDs boarding at the end of this leg.
            "alighting_rids"      - List of request IDs alighting at the end of this leg.
            "route_len"           - Number of nodes in the underlying path of this leg.

        assigned_routes (dict[int, list[list]]):
            vid → list of rows, one row per leg, each row aligned with leg_columns.
            Empty list means the vehicle has no current assignment.

    Example::

        {
            "leg_columns": ["status", "destination_pos", "duration", ...],
            "assigned_routes": {
                0: [],
                1: [["driving", [200, -1, 0.0], 180.0, ...],
                    ["boarding", [200, -1, 0.0], 30.0, ...]],
            }
        }
    """
    leg_fields = list(FieldGetters.LEG.keys())
    leg_getters = [FieldGetters.LEG[f] for f in leg_fields]
    return {
        "leg_columns": leg_fields,
        "assigned_routes": {
            v.vid: [[g(leg) for g in leg_getters] for leg in v.assigned_route]
            for v in fleetctrl.sim_vehicles
        },
    }


def observe_plan_stops(fleetctrl: "FleetControlBase") -> dict:
    """Collect full stop-level details for every vehicle's current VehiclePlan.

    A VehiclePlan is the operator's service schedule for a vehicle, consisting of an
    ordered list of PlanStops. Each PlanStop specifies a location, planned arrival and
    departure times, passenger boarding/alighting assignments, and scheduling constraints.
    Data is returned in columnar format.

    Returns:
        stop_columns (list[str]): Ordered list of field names, containing:
            "pos"                         - Stop location [node, edge, rel_pos], or None.
            "state"                       - Stop type name (e.g. "boarding_alighting").
            "boarding_rids"               - List of request IDs boarding at this stop.
            "alighting_rids"              - List of request IDs alighting at this stop.
            "planned_arrival_time"        - Planned arrival time (seconds), or None.
            "planned_departure_time"      - Planned departure time (seconds), or None.
            "remaining_time_to_departure" - Seconds until planned departure relative to
                                            current sim_time, or None.
            "duration"                    - Planned dwell time at this stop (seconds).
            "earliest_departure"          - Earliest allowed departure time (seconds).
            "earliest_start_time"         - Earliest allowed arrival time (seconds).
            "locked"                      - Whether this stop is locked (bool).
            "change_nr_pax"               - Net passenger change at this stop
                                            (positive = boarding, negative = alighting).
            "charging_power"              - Charging rate (kW); 0 or None for non-charging stops.
            "charging_task_id"            - Charging task identifier; None for non-charging stops.

        plan_stops (dict[int, list[list]]):
            vid → list of rows, one row per stop, each row aligned with stop_columns.
            Empty list means the vehicle's plan is currently empty (no pending requests).

    Example::

        {
            "stop_columns": ["pos", "state", "boarding_rids", "alighting_rids", ...],
            "plan_stops": {
                0: [],
                1: [[[142, -1, 0.0], "boarding_alighting", [3], [], 3720.0, 3750.0, ...],
                    [[200, -1, 0.0], "boarding_alighting", [], [3], 3900.0, 3900.0, ...]],
            }
        }
    """
    stop_fields = list(FieldGetters.STOP.keys())
    stop_getters = [FieldGetters.STOP[f] for f in stop_fields]
    sim_time = fleetctrl.sim_time
    return {
        "stop_columns": stop_fields,
        "plan_stops": {
            vid: [[g(ps, sim_time) for g in stop_getters] for ps in plan.list_plan_stops]
            for vid, plan in fleetctrl.veh_plans.items()
        },
    }


# ---------------------------------------------------------------------------
# Interval-gating utility
# ---------------------------------------------------------------------------

def make_interval_gated(
    observer_fn,
    recording_interval: int = 1,
    sim_start_time: int = 0,
    sim_time_step: int = 60,
):
    """Wrap any observer function to sample only once every N simulation time steps.

    On each trigger the wrapper checks whether the current simulation time satisfies
    the sampling condition: the wrapped function is called and its result returned only
    when (sim_time - sim_start_time) is divisible by (recording_interval * sim_time_step).
    Otherwise an empty dict {} is returned.

    Args:
        observer_fn (callable):     Observer function to wrap; signature (fleetctrl) -> dict.
        recording_interval (int):   Sampling period in time steps (default 1 = every step).
        sim_start_time (int):       Simulation start time in seconds, used to align the
                                    sampling phase with the scenario start.
        sim_time_step (int):        Duration of one simulation time step in seconds.

    Returns:
        callable: Wrapped observer with the same signature as observer_fn.

    Example::

        from src.ml_gym.Observers.fleetcontrol_observers import (
            observe_vehicle_positions, make_interval_gated
        )
        obs = make_interval_gated(observe_vehicle_positions, recording_interval=5,
                                  sim_start_time=cfg[G_SIM_START_TIME],
                                  sim_time_step=cfg[G_SIM_TIME_STEP])
        fp_ml_interface.register_observer(event, obs)
    """
    interval_seconds = recording_interval * sim_time_step

    def _gated(fleetctrl: "FleetControlBase") -> dict:
        if interval_seconds > 0:
            if (fleetctrl.sim_time - sim_start_time) % interval_seconds != 0:
                return {}
        return observer_fn(fleetctrl)

    _gated.__name__ = f"{observer_fn.__name__}_every_{recording_interval}_steps"
    return _gated
