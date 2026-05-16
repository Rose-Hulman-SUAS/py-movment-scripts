#!/usr/bin/env python3
"""
Self-contained AUTO-mission supervisor for ArduPilot Copter.

Mission behavior
----------------
1) On power-up, connect and stay in standby.
2) While disarmed, build and upload a fresh mission.
3) Wait for the vehicle to become BOTH:
      - armed
      - in AUTO mode
4) Let the autopilot execute the mission autonomously.
   The first mission item is TAKEOFF, so the mission performs its own takeoff.
5) Fly up to 15 user-specified transit waypoints.
6) Fly a lawnmower search pattern inside a 4-point search boundary.
7) Return to launch/home waypoint, LAND, and disarm.
8) After disarm, automatically reset back to standby so the next mission can be
   launched without restarting the script.

Fixed bugs
----------
- Added TAKEOFF_ALT_M and TRANSIT_ALT_M, which were used but not defined.
- Made MissionBuilder.build() accept transit waypoints as either:
      (lat, lon)
  or:
      (lat, lon, alt)
  so the existing TRANSIT_WAYPOINTS list with altitude values works correctly.
- Guarded mission upload against out-of-range mission requests.
- Added basic connection/heartbeat safety checks.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from enum import Enum, auto
from typing import List, Optional, Sequence, Tuple, Union

from pymavlink import mavutil

# peppa pig
# =============================================================================
# USER CONFIGURATION
# =============================================================================

# MAVLink connection string.
# SITL + MAVProxy example: udpin:0.0.0.0:14551
# Jetson + MAVProxy example: udpin:0.0.0.0:14551
CONNECT_STRING = "udpin:0.0.0.0:14551"

# -----------------------------------------------------------------------------
# Mission centered around:
#   39.503958, -87.321228
# -----------------------------------------------------------------------------

# Flight altitude:
# 12.0 m AGL ≈ 39.4 ft AGL
# This keeps the vehicle between 25 and 50 ft above ground.
TEST_ALT_M = 12.0

# These constants were referenced later in the original script but were missing.
TAKEOFF_ALT_M = TEST_ALT_M
TRANSIT_ALT_M = TEST_ALT_M
SEARCH_ALT_M = TEST_ALT_M
RETURN_HOME_ALT_M = TEST_ALT_M

# Phase 1: 15 user-selected GPS waypoints.
# These stay inside a roughly 100 m x 100 m test box around the SITL home point.
#
# This script now supports either:
#   (lat, lon)
# or:
#   (lat, lon, alt)
#
# Your current list uses (lat, lon, alt), so it works as-is.
TRANSIT_WAYPOINTS = [
    # Converted from DMS coordinates shown in the provided screenshots.
    # Format: (decimal_latitude, decimal_longitude, altitude_m)
    (39.5045778, -87.3208944, TEST_ALT_M),  # 39°30'16.48"N, 87°19'15.22"W
    (39.5009528, -87.3225250, TEST_ALT_M),  # 39°30'03.43"N, 87°19'21.09"W
    (39.5015278, -87.3274167, TEST_ALT_M),  # 39°30'05.50"N, 87°19'38.70"W
    (39.5045278, -87.3255583, TEST_ALT_M),  # 39°30'16.30"N, 87°19'32.01"W
    (39.4996250, -87.3219556, TEST_ALT_M),  # 39°29'58.65"N, 87°19'19.04"W
    (39.5028472, -87.3188139, TEST_ALT_M),  # 39°30'10.25"N, 87°19'07.73"W
    (39.5041278, -87.3154500, TEST_ALT_M),  # 39°30'14.86"N, 87°18'55.62"W
    (39.5053278, -87.3253778, TEST_ALT_M),  # 39°30'19.18"N, 87°19'31.36"W
]

# Pattern behavior.
#
# False = fly directly from each provided TRANSIT_WAYPOINT to the next one,
#         in the exact order listed. This is what you asked for: point-to-point
#         straight-line legs instead of a generated square/grid/lawnmower.
# True  = after the transit waypoints, also generate a lawnmower search pattern
#         inside SEARCH_BOUNDARY.
ENABLE_LAWNMOWER_SEARCH = True

# Your log shows the drone staying in GUIDED and printing WP_LOOP messages such as:
#   WP_LOOP: Going to WP 1/4 (loop 1/2)
# That means another GUIDED-mode controller is flying a 4-point loop/square.
# To make the drone fly this uploaded point-to-point mission, switch to AUTO
# after the vehicle arms.
AUTO_START_WHEN_ARMED = False

# Run mode.
#
# True = this script starts the mission itself:
#        wait until EKF/GPS position is ready -> switch AUTO -> arm -> mission runs.
#
# This avoids relying on the external WP_LOOP controller, which is what is flying
# the square. Do not run WP_LOOP at the same time as this script.
SCRIPT_STARTS_MISSION = True

# If WP_LOOP status text is seen, the script warns you because WP_LOOP is a
# separate controller that can override this point-to-point mission.
ABORT_IF_WP_LOOP_SEEN = True

# Optional Phase 2: lawnmower search boundary.
# This is ignored when ENABLE_LAWNMOWER_SEARCH = False.
# SEARCH_BOUNDARY = [
#     (39.5037394, -87.3216409),
#     (39.5043303, -87.3213621),
#     (39.5041766, -87.3208151),
#     (39.5035857, -87.3210939),
# ]
SEARCH_BOUNDARY = [
    (39.4993444, -87.3299056),
    (39.5051444, -87.3271778),
    (39.5044556, -87.3200889),
    (39.5000361, -87.3202833),
]
LANE_SPACING_M = 12.0

# Manual override / pause modes.
# If the pilot leaves AUTO for one of these modes, the mission is treated as
# paused. If the pilot later switches back into AUTO while still armed, the
# script resumes monitoring.
PAUSE_MODES = {
    "STABILIZE",
    "ALT_HOLD",
    "LOITER",
    "BRAKE",
    "POSHOLD",
    "LAND",
    "RTL",
}

# Polling and logging intervals.
HEARTBEAT_POLL_S = 0.2
SEQ_LOG_PERIOD_S = 1.0
STATUS_LOG_PERIOD_S = 3.0


# =============================================================================
# TYPE ALIASES
# =============================================================================

TransitPoint = Union[Tuple[float, float], Tuple[float, float, float]]
LatLon = Tuple[float, float]
LatLonAlt = Tuple[float, float, float]


# =============================================================================
# SMALL GEOMETRY UTILITIES
# =============================================================================


def meters_per_deg_lat() -> float:
    """Approximate conversion from latitude degrees to meters."""
    return 111_320.0



def meters_per_deg_lon(lat_deg: float) -> float:
    """Approximate conversion from longitude degrees to meters at latitude."""
    return 111_320.0 * math.cos(math.radians(lat_deg))



def latlon_to_local_ne(
    lat_deg: float,
    lon_deg: float,
    ref_lat_deg: float,
    ref_lon_deg: float,
) -> Tuple[float, float]:
    """
    Convert lat/lon to a local North-East frame in meters.

    This is a simple local tangent-plane approximation. It is more than accurate
    enough for mission planning over small search boxes.
    """
    north_m = (lat_deg - ref_lat_deg) * meters_per_deg_lat()
    east_m = (lon_deg - ref_lon_deg) * meters_per_deg_lon(ref_lat_deg)
    return north_m, east_m



def local_ne_to_latlon(
    north_m: float,
    east_m: float,
    ref_lat_deg: float,
    ref_lon_deg: float,
) -> Tuple[float, float]:
    """Inverse of latlon_to_local_ne()."""
    lat_deg = ref_lat_deg + north_m / meters_per_deg_lat()
    lon_deg = ref_lon_deg + east_m / meters_per_deg_lon(ref_lat_deg)
    return lat_deg, lon_deg



def sort_polygon_points(points_xy: Sequence[Tuple[float, float]]) -> List[Tuple[float, float]]:
    """
    Sort a set of convex polygon points around their centroid.

    The boundary is defined by four GPS coordinates. Users often provide them in
    perimeter order already, but this sorting step makes the script more
    forgiving for convex quadrilaterals.
    """
    if len(points_xy) < 3:
        raise ValueError("A polygon must contain at least 3 points")

    cx = sum(p[0] for p in points_xy) / len(points_xy)
    cy = sum(p[1] for p in points_xy) / len(points_xy)
    return sorted(points_xy, key=lambda p: math.atan2(p[1] - cy, p[0] - cx))



def normalize(x: float, y: float) -> Tuple[float, float]:
    mag = math.hypot(x, y)
    if mag <= 1e-9:
        raise ValueError("Cannot normalize zero-length vector")
    return x / mag, y / mag



def choose_sweep_axes(
    points_xy: Sequence[Tuple[float, float]],
) -> Tuple[Tuple[float, float], Tuple[float, float]]:
    """
    Choose the lawnmower along-track and cross-track axes.

    Strategy:
    - Sort the boundary points around the centroid.
    - Find the longest polygon edge.
    - Sweep along the longest edge direction.
    """
    pts = sort_polygon_points(points_xy)

    longest_len = -1.0
    longest_vec: Optional[Tuple[float, float]] = None

    for i in range(len(pts)):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % len(pts)]
        dx = x2 - x1
        dy = y2 - y1
        edge_len = math.hypot(dx, dy)

        if edge_len > longest_len:
            longest_len = edge_len
            longest_vec = (dx, dy)

    if longest_vec is None:
        raise ValueError("Could not determine sweep axis")

    ux, uy = normalize(longest_vec[0], longest_vec[1])

    # Perpendicular axis.
    vx, vy = -uy, ux
    return (ux, uy), (vx, vy)



def project_to_uv(
    north_m: float,
    east_m: float,
    u_axis: Tuple[float, float],
    v_axis: Tuple[float, float],
) -> Tuple[float, float]:
    """
    Project a local NE point into a rotated (u, v) coordinate frame.

    u = coordinate along the sweep direction
    v = coordinate across the sweep lanes
    """
    u = north_m * u_axis[0] + east_m * u_axis[1]
    v = north_m * v_axis[0] + east_m * v_axis[1]
    return u, v



def uv_to_ne(
    u: float,
    v: float,
    u_axis: Tuple[float, float],
    v_axis: Tuple[float, float],
) -> Tuple[float, float]:
    """Inverse of project_to_uv()."""
    north_m = u * u_axis[0] + v * v_axis[0]
    east_m = u * u_axis[1] + v * v_axis[1]
    return north_m, east_m


#test
def line_polygon_intersections_u(
    polygon_uv: Sequence[Tuple[float, float]],
    v_query: float,
) -> List[float]:
    """
    Intersect the horizontal line v = v_query with a convex polygon in UV space.

    Returns the corresponding u coordinates of the intersections.
    The half-open crossing test avoids double-counting vertices.
    """
    intersections: List[float] = []
    n = len(polygon_uv)

    for i in range(n):
        u1, v1 = polygon_uv[i]
        u2, v2 = polygon_uv[(i + 1) % n]

        # Ignore edges that are effectively horizontal in v-space.
        if abs(v2 - v1) < 1e-9:
            continue

        # Half-open interval test to avoid duplicate hits at vertices.
        crosses = (v1 <= v_query < v2) or (v2 <= v_query < v1)
        if not crosses:
            continue

        t = (v_query - v1) / (v2 - v1)
        u = u1 + t * (u2 - u1)
        intersections.append(u)

    intersections.sort()
    return intersections



def build_lawnmower_waypoints(
    boundary_latlon: Sequence[LatLon],
    lane_spacing_m: float,
    altitude_m: float,
) -> List[LatLonAlt]:
    """
    Build a lawnmower pattern inside a 4-point boundary.

    Steps:
    1) Convert the 4 GPS points into a local North-East frame.
    2) Choose a sweep axis aligned with the longest boundary edge.
    3) Rotate the polygon into that UV frame.
    4) Lay down horizontal sweep lines separated by lane_spacing_m.
    5) Intersect each sweep line with the polygon.
    6) Alternate direction each lane for a true lawnmower path.
    """
    if len(boundary_latlon) != 4:
        raise ValueError("Search boundary must contain exactly 4 GPS points")
    if lane_spacing_m <= 0.0:
        raise ValueError("Lane spacing must be positive")
    if altitude_m <= 0.0:
        raise ValueError("Search altitude must be positive")

    ref_lat, ref_lon = boundary_latlon[0]

    boundary_ne = [
        latlon_to_local_ne(lat, lon, ref_lat, ref_lon)
        for lat, lon in boundary_latlon
    ]

    boundary_ne = sort_polygon_points(boundary_ne)
    u_axis, v_axis = choose_sweep_axes(boundary_ne)

    polygon_uv = [project_to_uv(n, e, u_axis, v_axis) for n, e in boundary_ne]

    min_v = min(v for _, v in polygon_uv)
    max_v = max(v for _, v in polygon_uv)
    span_v = max_v - min_v

    if span_v < 1.0:
        raise ValueError("Search boundary is too narrow for a lawnmower search")

    # Center the lanes within the polygon width.
    # This avoids pathological cases where a lane lies exactly on a polygon edge.
    lane_count = max(1, int(math.floor(span_v / lane_spacing_m)) + 1)
    used_span = (lane_count - 1) * lane_spacing_m
    first_v = (min_v + max_v - used_span) / 2.0

    waypoints: List[LatLonAlt] = []
    reverse = False

    for i in range(lane_count):
        v_here = first_v + i * lane_spacing_m
        intersections_u = line_polygon_intersections_u(polygon_uv, v_here)

        # For a convex quadrilateral, a useful sweep line should intersect twice.
        if len(intersections_u) < 2:
            continue

        u_start = intersections_u[0]
        u_end = intersections_u[-1]

        if reverse:
            u_start, u_end = u_end, u_start

        n1, e1 = uv_to_ne(u_start, v_here, u_axis, v_axis)
        n2, e2 = uv_to_ne(u_end, v_here, u_axis, v_axis)

        lat1, lon1 = local_ne_to_latlon(n1, e1, ref_lat, ref_lon)
        lat2, lon2 = local_ne_to_latlon(n2, e2, ref_lat, ref_lon)

        waypoints.append((lat1, lon1, altitude_m))
        waypoints.append((lat2, lon2, altitude_m))

        reverse = not reverse

    if not waypoints:
        raise ValueError("No valid lawnmower waypoints were generated")

    return waypoints


# =============================================================================
# MISSION DATA STRUCTURES
# =============================================================================


@dataclass
class MissionItem:
    seq: int
    frame: int
    command: int
    current: int
    autocontinue: int
    p1: float
    p2: float
    p3: float
    p4: float
    lat: float
    lon: float
    alt: float


class MissionBuilder:
    """Builds the full AUTO mission as mission items."""

    FRAME = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT

    def __init__(self):
        self.items: List[MissionItem] = []

    def _append(
        self,
        command: int,
        lat: float,
        lon: float,
        alt: float,
        p1: float = 0.0,
        p2: float = 0.0,
        p3: float = 0.0,
        p4: float = float("nan"),
    ):
        self.items.append(
            MissionItem(
                seq=len(self.items),
                frame=self.FRAME,
                command=command,
                current=1 if len(self.items) == 0 else 0,
                autocontinue=1,
                p1=p1,
                p2=p2,
                p3=p3,
                p4=p4,
                lat=lat,
                lon=lon,
                alt=alt,
            )
        )

    def add_takeoff(self, lat: float, lon: float, alt: float):
        """
        AUTO mission takeoff.

        In Copter AUTO, a mission TAKEOFF command can be the first mission item.
        The autopilot then performs takeoff autonomously before continuing.
        """
        if alt <= 0.0:
            raise ValueError("Takeoff altitude must be positive")

        self._append(
            command=mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            lat=lat,
            lon=lon,
            alt=alt,
        )

    def add_waypoint(self, lat: float, lon: float, alt: float, hold_s: float = 0.0):
        if alt < 0.0:
            raise ValueError("Waypoint altitude cannot be negative")

        self._append(
            command=mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            lat=lat,
            lon=lon,
            alt=alt,
            p1=hold_s,
        )

    def add_land(self, lat: float, lon: float, alt: float = 0.0):
        self._append(
            command=mavutil.mavlink.MAV_CMD_NAV_LAND,
            lat=lat,
            lon=lon,
            alt=alt,
        )

    @staticmethod
    def normalize_transit_point(point: TransitPoint, default_alt_m: float) -> LatLonAlt:
        """
        Accept either:
            (lat, lon)
        or:
            (lat, lon, alt)

        This fixes the original mismatch where TRANSIT_WAYPOINTS contained
        altitude but build() tried to unpack only lat/lon.
        """
        if len(point) == 2:
            lat, lon = point
            return lat, lon, default_alt_m

        if len(point) == 3:
            lat, lon, alt = point
            return lat, lon, alt

        raise ValueError(f"Transit waypoint must be (lat, lon) or (lat, lon, alt), got: {point}")

    def build(
        self,
        home_lat: float,
        home_lon: float,
        transit_points: Sequence[TransitPoint],
        boundary_points: Sequence[LatLon],
        takeoff_alt_m: float,
        transit_alt_m: float,
        search_alt_m: float,
        return_home_alt_m: float,
        lane_spacing_m: float,
        enable_lawnmower_search: bool = False,
    ) -> List[MissionItem]:
        """
        Build the complete mission.

        Default behavior:
        - take off
        - fly directly from each TRANSIT_WAYPOINT to the next one in order
        - return home
        - land

        If enable_lawnmower_search is True, the script also adds the generated
        lawnmower search after the point-to-point transit route.
        """
        self.items = []

        if len(transit_points) > 15:
            raise ValueError("At most 15 transit GPS waypoints are supported")

        # 1) Fly straight-line mission legs through the provided points,
        #    exactly in the order listed in TRANSIT_WAYPOINTS.
        #
        # Takeoff is handled in GUIDED before AUTO starts. That avoids the
        # ArduCopter error: "Auto: Missing Takeoff Cmd" if AUTO starts while the
        # mission pointer has advanced past the TAKEOFF item.
        for point in transit_points:
            lat, lon, alt = self.normalize_transit_point(point, transit_alt_m)
            self.add_waypoint(lat, lon, alt)

        # 2) Optional generated lawnmower search. Disabled by default.
        if enable_lawnmower_search:
            search_waypoints = build_lawnmower_waypoints(
                boundary_latlon=boundary_points,
                lane_spacing_m=lane_spacing_m,
                altitude_m=search_alt_m,
            )
            for lat, lon, alt in search_waypoints:
                self.add_waypoint(lat, lon, alt)

        # 3) Return to launch location and land.
        self.add_waypoint(home_lat, home_lon, return_home_alt_m)
        self.add_land(home_lat, home_lon, 0.0)

        return self.items


# =============================================================================
# MAVLINK SUPERVISOR
# =============================================================================


class RunState(Enum):
    STARTUP = auto()
    STANDBY = auto()
    ACTIVE = auto()
    PAUSED = auto()
    RESETTING = auto()


class MissionSupervisor:
    """
    Long-running mission supervisor.

    Key behaviors:
    - connects once and stays running
    - stages the mission while disarmed
    - waits for AUTO + armed before treating the mission as active
    - allows mid-mission pause by leaving AUTO
    - returns to standby after landing/disarm so the next run can happen
      without restarting the script
    """

    def __init__(self, connection_string: str):
        self.connection_string = connection_string
        self.master: Optional[mavutil.mavfile] = None

        self.current_mode: Optional[str] = None
        self.armed: bool = False
        self.current_seq: Optional[int] = None
        self.last_logged_seq: Optional[int] = None
        self.home_lat: Optional[float] = None
        self.home_lon: Optional[float] = None
        self.relative_alt_m: float = 0.0
        self.last_status_text: Optional[str] = None

        self.state = RunState.STARTUP
        self.mission_items: List[MissionItem] = []
        self.mission_loaded = False
        self.run_counter = 0
        self.last_seq_log_time = 0.0
        self.last_wait_log_time = 0.0

    # -------------------------------------------------------------------------
    # Logging / basic message handling
    # -------------------------------------------------------------------------

    def log(self, text: str):
        print(f"[{time.strftime('%H:%M:%S')}] {text}", flush=True)

    def require_master(self):
        if self.master is None:
            raise RuntimeError("MAVLink connection has not been established")
        return self.master

    def connect(self):
        self.log(f"Connecting to {self.connection_string}")
        self.master = mavutil.mavlink_connection(
            self.connection_string,
            source_system=200,
            source_component=mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER,
        )

        self.master.wait_heartbeat(timeout=30)
        self.current_mode = self.master.flightmode

        self.log(
            f"Heartbeat received from sys={self.master.target_system}, "
            f"comp={self.master.target_component}, mode={self.current_mode}"
        )

    def poll(self, timeout: float = HEARTBEAT_POLL_S):
        master = self.require_master()

        msg = master.recv_match(blocking=True, timeout=timeout)
        if msg is None:
            return None

        msg_type = msg.get_type()

        if msg_type == "HEARTBEAT":
            self.current_mode = master.flightmode
            self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

        elif msg_type == "MISSION_CURRENT":
            self.current_seq = msg.seq

        elif msg_type == "HOME_POSITION":
            self.home_lat = msg.latitude / 1e7
            self.home_lon = msg.longitude / 1e7

        elif msg_type == "GLOBAL_POSITION_INT":
            self.relative_alt_m = msg.relative_alt / 1000.0

        elif msg_type == "STATUSTEXT":
            text = getattr(msg, "text", "").strip(" ")
            if text and text != self.last_status_text:
                self.last_status_text = text
                self.log(f"STATUSTEXT: {text}")

            if ABORT_IF_WP_LOOP_SEEN and "WP_LOOP:" in text:
                raise RuntimeError(
                    "WP_LOOP is active. That external controller is what is flying "
                    "the square/loop pattern. Stop or disable WP_LOOP before running "
                    "this point-to-point mission script."
                )

        return msg

    # -------------------------------------------------------------------------
    # Vehicle information / mission protocol helpers
    # -------------------------------------------------------------------------

    def request_home_position(self, timeout_s: float = 10.0) -> Tuple[float, float]:
        """
        Get the vehicle home position.

        Some SITL starts do not immediately answer MAV_CMD_GET_HOME_POSITION with
        a HOME_POSITION message, especially while GPS is still initializing. In
        that case, fall back to the current GLOBAL_POSITION_INT position so the
        mission can still be staged instead of crashing.
        """
        master = self.require_master()

        self.home_lat = None
        self.home_lon = None

        fallback_lat: Optional[float] = None
        fallback_lon: Optional[float] = None

        self.log("Requesting HOME_POSITION")
        master.mav.command_long_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_CMD_GET_HOME_POSITION,
            0,
            0, 0, 0, 0, 0, 0, 0,
        )

        end_time = time.time() + timeout_s
        while time.time() < end_time:
            msg = master.recv_match(
                type=["HOME_POSITION", "GLOBAL_POSITION_INT", "GPS_RAW_INT", "STATUSTEXT", "HEARTBEAT"],
                blocking=True,
                timeout=0.5,
            )

            if msg is None:
                continue

            msg_type = msg.get_type()

            if msg_type == "HEARTBEAT":
                self.current_mode = master.flightmode
                self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

            elif msg_type == "STATUSTEXT":
                text = getattr(msg, "text", "").strip(" ")
                if text and text != self.last_status_text:
                    self.last_status_text = text
                    self.log(f"STATUSTEXT: {text}")

            elif msg_type == "HOME_POSITION":
                self.home_lat = msg.latitude / 1e7
                self.home_lon = msg.longitude / 1e7
                self.log(f"Home = ({self.home_lat:.7f}, {self.home_lon:.7f})")
                return self.home_lat, self.home_lon

            elif msg_type == "GLOBAL_POSITION_INT":
                # Keep this as a fallback only. HOME_POSITION is preferred when available.
                fallback_lat = msg.lat / 1e7
                fallback_lon = msg.lon / 1e7
                self.relative_alt_m = msg.relative_alt / 1000.0

            elif msg_type == "GPS_RAW_INT":
                # If GPS is still initializing, keep waiting until timeout.
                pass

        if fallback_lat is not None and fallback_lon is not None:
            self.home_lat = fallback_lat
            self.home_lon = fallback_lon
            self.log(
                "HOME_POSITION not received; using current GLOBAL_POSITION_INT "
                f"as home fallback = ({self.home_lat:.7f}, {self.home_lon:.7f})"
            )
            return self.home_lat, self.home_lon

        raise TimeoutError(
            "Timed out waiting for HOME_POSITION and no GLOBAL_POSITION_INT fallback was available. "
            "Wait for GPS EKF/home initialization, or increase timeout_s."
        )

    def set_mode(self, mode_name: str):
        """Request a flight mode by name."""
        master = self.require_master()
        mapping = master.mode_mapping()
        if mode_name not in mapping:
            raise ValueError(f"Mode {mode_name!r} is not available. Available modes: {sorted(mapping.keys())}")
        self.log(f"Requesting mode {mode_name}")
        master.set_mode(mapping[mode_name])

    def clear_mission(self, timeout_s: float = 5.0):
        """
        Clear the old mission and drain the resulting ACK.

        The previous version could accidentally read the MISSION_ACK from
        MISSION_CLEAR_ALL during the next upload step and think the new mission
        had uploaded even though no MISSION_REQUEST_INT items were sent. That is
        what caused ArduPilot to later say: "Mode requires mission".
        """
        master = self.require_master()

        self.log("Clearing old mission")
        master.mav.mission_clear_all_send(
            master.target_system,
            master.target_component,
        )

        end_time = time.time() + timeout_s
        while time.time() < end_time:
            msg = master.recv_match(
                type=["MISSION_ACK", "STATUSTEXT"],
                blocking=True,
                timeout=0.5,
            )
            if msg is None:
                continue

            msg_type = msg.get_type()

            if msg_type == "STATUSTEXT":
                text = getattr(msg, "text", "").strip(" ")
                if text and text != self.last_status_text:
                    self.last_status_text = text
                    self.log(f"STATUSTEXT: {text}")

            elif msg_type == "MISSION_ACK":
                self.log(f"Mission clear ACK received, type={msg.type}")
                break

        # Drain any late mission-protocol leftovers so upload_mission starts clean.
        while True:
            msg = master.recv_match(
                type=["MISSION_ACK", "MISSION_REQUEST", "MISSION_REQUEST_INT"],
                blocking=False,
            )
            if msg is None:
                break
            self.log(f"Drained stale {msg.get_type()} before upload")

    def upload_mission(self, items: Sequence[MissionItem], timeout_s: float = 30.0):
        """
        Upload mission items using MISSION_ITEM_INT.

        Important: ignore any early MISSION_ACK until every requested item has
        actually been sent. Otherwise a stale ACK from mission clearing can make
        the script believe the upload succeeded, while ArduPilot has no mission.
        """
        master = self.require_master()

        if not items:
            raise ValueError("Cannot upload an empty mission")

        self.log(f"Uploading {len(items)} mission items")

        master.mav.mission_count_send(
            master.target_system,
            master.target_component,
            len(items),
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
        )

        sent_sequences = set()
        got_final_ack = False
        end_time = time.time() + timeout_s

        while time.time() < end_time:
            msg = master.recv_match(
                type=["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK", "STATUSTEXT"],
                blocking=True,
                timeout=1.0,
            )
            if msg is None:
                continue

            msg_type = msg.get_type()

            if msg_type == "STATUSTEXT":
                text = getattr(msg, "text", "").strip(" ")
                if text and text != self.last_status_text:
                    self.last_status_text = text
                    self.log(f"STATUSTEXT: {text}")
                continue

            if msg_type in ("MISSION_REQUEST", "MISSION_REQUEST_INT"):
                seq = msg.seq

                if seq < 0 or seq >= len(items):
                    raise IndexError(f"Autopilot requested invalid mission seq {seq}")

                item = items[seq]
                self.log(
                    f"Sending item {seq:02d}: cmd={item.command}, "
                    f"lat={item.lat:.7f}, lon={item.lon:.7f}, alt={item.alt:.1f}"
                )

                master.mav.mission_item_int_send(
                    master.target_system,
                    master.target_component,
                    item.seq,
                    item.frame,
                    item.command,
                    item.current,
                    item.autocontinue,
                    item.p1,
                    item.p2,
                    item.p3,
                    item.p4,
                    int(item.lat * 1e7),
                    int(item.lon * 1e7),
                    item.alt,
                    mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                )
                sent_sequences.add(seq)
                continue

            if msg_type == "MISSION_ACK":
                if len(sent_sequences) < len(items):
                    self.log(
                        f"Ignoring early/stale MISSION_ACK type={msg.type}; "
                        f"only sent {len(sent_sequences)}/{len(items)} items"
                    )
                    continue

                if msg.type != mavutil.mavlink.MAV_MISSION_ACCEPTED:
                    raise RuntimeError(f"Mission upload failed with ACK type={msg.type}")

                got_final_ack = True
                self.log(f"MISSION_ACK received, type={msg.type}")
                break

        missing = sorted(set(range(len(items))) - sent_sequences)
        if missing:
            raise TimeoutError(f"Mission upload timed out; missing requested items: {missing}")

        if not got_final_ack:
            raise TimeoutError("Mission upload timed out waiting for final MISSION_ACK")

        # Ask ArduPilot how many mission items it now has. This catches the exact
        # failure mode where AUTO says 'Mode requires mission'.
        master.mav.mission_request_list_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
        )

        verify_end = time.time() + 5.0
        while time.time() < verify_end:
            msg = master.recv_match(type=["MISSION_COUNT", "STATUSTEXT"], blocking=True, timeout=0.5)
            if msg is None:
                continue
            if msg.get_type() == "STATUSTEXT":
                text = getattr(msg, "text", "").strip(" ")
                if text and text != self.last_status_text:
                    self.last_status_text = text
                    self.log(f"STATUSTEXT: {text}")
                continue
            if msg.get_type() == "MISSION_COUNT":
                self.log(f"Verified mission count on vehicle: {msg.count}")
                if msg.count != len(items):
                    raise RuntimeError(
                        f"Vehicle mission count is {msg.count}, expected {len(items)}"
                    )
                return

        raise TimeoutError("Could not verify uploaded mission count")

    def wait_until_position_ready(self, timeout_s: float = 30.0):
        """
        Wait until the autopilot has a usable GPS/EKF position estimate.

        Do not depend only on STATUSTEXT. In SITL, messages like "pre-arm good"
        and "EKF3 IMU0 is using GPS" may be printed before this Python function
        starts waiting, so this function also accepts valid GLOBAL_POSITION_INT
        data or an already-known HOME_POSITION as readiness evidence.
        """
        self.log("Waiting for EKF/GPS position estimate before starting mission")

        start_time = time.time()
        end_time = start_time + timeout_s
        saw_valid_position = False

        while time.time() < end_time:
            msg = self.poll(0.5)

            if self.last_status_text:
                lower_text = self.last_status_text.lower()
                if "pre-arm good" in lower_text or "is using gps" in lower_text:
                    self.log("Position estimate appears ready from STATUSTEXT")
                    return

            if msg is not None and msg.get_type() == "GLOBAL_POSITION_INT":
                if abs(msg.lat) > 1000 and abs(msg.lon) > 1000:
                    saw_valid_position = True

            # HOME_POSITION was already received before mission upload in your logs.
            # If we also have a valid GLOBAL_POSITION_INT, or we have waited a few
            # seconds after HOME_POSITION, proceed instead of hanging forever.
            if self.home_lat is not None and self.home_lon is not None:
                if saw_valid_position or time.time() - start_time >= 3.0:
                    self.log("Position estimate appears ready from HOME/GLOBAL position")
                    return

        raise TimeoutError("Timed out waiting for EKF/GPS position estimate")

    def arm_vehicle(self, timeout_s: float = 30.0):
        """Arm the vehicle and wait until HEARTBEAT confirms armed."""
        master = self.require_master()

        if self.armed:
            return

        self.log("Arming vehicle")
        master.mav.command_long_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1,
            0, 0, 0, 0, 0, 0,
        )

        end_time = time.time() + timeout_s
        while time.time() < end_time:
            self.poll(0.5)
            if self.armed:
                self.log("Vehicle armed")
                return

        raise TimeoutError("Timed out waiting for vehicle to arm")

    def guided_takeoff(self, target_alt_m: float, timeout_s: float = 45.0):
        """Take off in GUIDED and wait until the vehicle reaches target altitude."""
        master = self.require_master()

        self.log(f"Starting GUIDED takeoff to {target_alt_m:.1f} m")
        master.mav.command_long_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0, 0, 0, 0,
            0, 0,
            target_alt_m,
        )

        end_time = time.time() + timeout_s
        while time.time() < end_time:
            self.poll(0.5)
            self.log(f"TAKEOFF | rel_alt={self.relative_alt_m:.1f} m")
            if self.relative_alt_m >= target_alt_m * 0.80:
                self.log("Guided takeoff complete")
                return

        raise TimeoutError("Timed out waiting for guided takeoff")

    def start_uploaded_auto_mission(self):
        """
        Start the uploaded point-to-point mission.

        This version does takeoff in GUIDED, then switches to AUTO after the
        vehicle is airborne. That avoids ArduCopter's:
            "Auto: Missing Takeoff Cmd"
        because AUTO is no longer responsible for ground takeoff.

        AUTO starts at mission item 0, which is now the first GPS waypoint.
        """
        self.wait_until_position_ready()

        # Arm and take off in GUIDED first.
        if self.current_mode != "GUIDED":
            self.set_mode("GUIDED")
            time.sleep(1.0)

        self.arm_vehicle()
        self.guided_takeoff(TAKEOFF_ALT_M)

        # Start AUTO at the first uploaded waypoint after takeoff.
        self.reset_mission_pointer()
        self.set_mode("AUTO")
        time.sleep(1.0)

        self.run_counter += 1
        self.state = RunState.ACTIVE
        self.last_logged_seq = None
        self.log(f"AUTO point-to-point mission run {self.run_counter} started.")

    def reset_mission_pointer(self):
        """
        Reset mission execution to item 0.

        On Copter, the mission pointer resets on disarm anyway, but resetting it
        explicitly after upload makes the standby state easier to reason about.
        """
        master = self.require_master()

        self.log("Resetting mission pointer to item 0")
        try:
            master.waypoint_set_current_send(0)
        except Exception as exc:
            self.log(f"Mission pointer reset warning: {exc}")

        time.sleep(0.2)
        self.current_seq = 0
        self.last_logged_seq = None

    def print_summary(self, items: Sequence[MissionItem]):
        self.log("Mission summary")
        for item in items:
            self.log(
                f"  seq={item.seq:02d} cmd={item.command} "
                f"lat={item.lat:.7f} lon={item.lon:.7f} alt={item.alt:.1f}"
            )

    # -------------------------------------------------------------------------
    # Mission preparation and state transitions
    # -------------------------------------------------------------------------

    def prepare_mission_while_disarmed(self):
        """
        Stage a fresh mission while the vehicle is safely disarmed.

        This is called:
        - on first startup
        - after a completed mission and disarm
        - after an aborted run once the vehicle is disarmed again
        """
        if self.armed:
            return

        home_lat, home_lon = self.request_home_position()

        builder = MissionBuilder()
        self.mission_items = builder.build(
            home_lat=home_lat,
            home_lon=home_lon,
            transit_points=TRANSIT_WAYPOINTS,
            boundary_points=SEARCH_BOUNDARY,
            takeoff_alt_m=TAKEOFF_ALT_M,
            transit_alt_m=TRANSIT_ALT_M,
            search_alt_m=SEARCH_ALT_M,
            return_home_alt_m=RETURN_HOME_ALT_M,
            lane_spacing_m=LANE_SPACING_M,
            enable_lawnmower_search=ENABLE_LAWNMOWER_SEARCH,
        )

        self.print_summary(self.mission_items)
        self.clear_mission()
        self.upload_mission(self.mission_items)
        self.reset_mission_pointer()

        self.mission_loaded = True
        self.state = RunState.STANDBY

        if SCRIPT_STARTS_MISSION:
            self.log("Mission staged. Starting uploaded AUTO point-to-point mission.")
            self.start_uploaded_auto_mission()
        else:
            self.log("Mission staged. Waiting for AUTO + ARMED trigger.")

    def standby_step(self):
        """Standby behavior after mission staging."""
        now = time.time()

        if now - self.last_wait_log_time >= STATUS_LOG_PERIOD_S:
            self.log(
                f"STANDBY | mode={self.current_mode} armed={self.armed} "
                f"home=({self.home_lat}, {self.home_lon})"
            )
            self.last_wait_log_time = now

        if not self.mission_loaded and not self.armed:
            self.prepare_mission_while_disarmed()
            return

        # If the vehicle stays in GUIDED, a different controller can keep flying
        # its own WP_LOOP square. Force AUTO once armed so ArduPilot runs the
        # mission uploaded by this script: point 1 -> point 2 -> ... -> point 8.
        if self.mission_loaded and self.armed and self.current_mode != "AUTO":
            if AUTO_START_WHEN_ARMED:
                self.log(
                    f"Vehicle is armed in {self.current_mode}; switching to AUTO "
                    "to run uploaded point-to-point mission."
                )
                self.set_mode("AUTO")
                return

        # Mission begins only when BOTH conditions are true.
        if self.mission_loaded and self.armed and self.current_mode == "AUTO":
            self.run_counter += 1
            self.state = RunState.ACTIVE
            self.last_logged_seq = None
            self.log(f"AUTO + ARMED detected. Mission run {self.run_counter} starting.")

    def active_step(self):
        """Monitoring while the autopilot is actively executing the AUTO mission."""
        if not self.armed:
            self.log("Vehicle disarmed while ACTIVE. Returning to reset cycle.")
            self.state = RunState.RESETTING
            return

        if self.current_mode != "AUTO":
            self.log(f"AUTO exited to {self.current_mode}. Mission is now paused by pilot.")
            self.state = RunState.PAUSED
            return

        now = time.time()

        if self.current_seq is not None and self.current_seq != self.last_logged_seq:
            self.log(f"MISSION_CURRENT = {self.current_seq}")
            self.last_logged_seq = self.current_seq
            self.last_seq_log_time = now

        elif now - self.last_seq_log_time >= SEQ_LOG_PERIOD_S:
            self.log(
                f"ACTIVE | seq={self.current_seq} mode={self.current_mode} "
                f"armed={self.armed} rel_alt={self.relative_alt_m:.1f}"
            )
            self.last_seq_log_time = now

    def paused_step(self):
        """
        Mission pause behavior.

        If the pilot switches back into AUTO while still armed, the script simply
        resumes monitoring the same mission. If the vehicle disarms, the script
        goes into its reset / restage cycle.
        """
        now = time.time()

        if now - self.last_wait_log_time >= STATUS_LOG_PERIOD_S:
            self.log(f"PAUSED | mode={self.current_mode} armed={self.armed}")
            self.last_wait_log_time = now

        if not self.armed:
            self.log("Vehicle disarmed while PAUSED. Returning to reset cycle.")
            self.state = RunState.RESETTING
            return

        if self.current_mode == "AUTO":
            self.log("AUTO re-entered while still armed. Resuming mission monitoring.")
            self.state = RunState.ACTIVE
            return

    def resetting_step(self):
        """
        Reset after a completed or aborted run.

        The process does not exit. It clears runtime state, restages the mission
        while disarmed, and returns to standby so the next mission can be launched
        without restarting Python, MAVProxy, Gazebo, or the autopilot.
        """
        if self.armed:
            return

        self.log("Resetting supervisor for next run")
        self.mission_loaded = False
        self.current_seq = None
        self.last_logged_seq = None
        self.home_lat = None
        self.home_lon = None
        self.relative_alt_m = 0.0

        self.prepare_mission_while_disarmed()

    # -------------------------------------------------------------------------
    # Main loop
    # -------------------------------------------------------------------------

    def run_forever(self):
        self.connect()
        self.state = RunState.RESETTING

        while True:
            self.poll(HEARTBEAT_POLL_S)

            if self.state == RunState.STANDBY:
                self.standby_step()
            elif self.state == RunState.ACTIVE:
                self.active_step()
            elif self.state == RunState.PAUSED:
                self.paused_step()
            elif self.state == RunState.RESETTING:
                self.resetting_step()
            elif self.state == RunState.STARTUP:
                self.state = RunState.RESETTING


# =============================================================================
# ENTRY POINT
# =============================================================================


def main():
    supervisor = MissionSupervisor(CONNECT_STRING)
    supervisor.run_forever()


if __name__ == "__main__":
    main()