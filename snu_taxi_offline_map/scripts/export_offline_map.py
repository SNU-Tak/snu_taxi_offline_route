#!/usr/bin/env python3
"""export_offline_map.py — Export the lane layer of an offline map from CARLA.

Reads map_export.yaml, connects to a running CARLA simulator, and writes
<map-dir>/lanes/graph.yaml + lanes/metadata.yaml, where <map-dir> is the
running map's folder under snu_taxi_offline_map/assets (snu_taxi_offline_map/assets/<map>/).
Re-run whenever the CARLA package changes. If a goals/named.yaml exists it
validates that each entry_lane_id resolves to an extracted lane.

Expected to run against a live CARLA simulator. The 'carla' Python
package must be importable (source the CARLA Python API setup, e.g.
the egg shipped with the CARLA install).
"""

from __future__ import annotations

import argparse
import glob
import os
import sys
from collections import defaultdict
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Tuple

import yaml


def find_vendored_carla_api():
    candidates = []
    env_path = os.environ.get("CARLA_PYTHONAPI_ROOT")
    if env_path:
        candidates.append(env_path)
    for candidate in candidates:
        if os.path.isdir(os.path.join(candidate, "carla")):
            return candidate
    return None


def import_carla():
    # carla from the environment first, else CARLA_PYTHONAPI_ROOT or the wheel
    # under $CARLA_ROOT/PythonAPI/carla/dist.
    try:
        import carla  # type: ignore

        return carla
    except ImportError:
        pass

    carla_root = os.environ.get("CARLA_ROOT", "")
    if not carla_root and not os.environ.get("CARLA_PYTHONAPI_ROOT"):
        raise SystemExit(
            "carla Python module not found: install the CARLA wheel or set "
            "CARLA_ROOT (CARLA install dir) / CARLA_PYTHONAPI_ROOT")
    python_api = os.path.join(carla_root, "PythonAPI", "carla")
    dist_dir = os.path.join(python_api, "dist")
    version_tag = f"cp{sys.version_info.major}{sys.version_info.minor}"
    wheels = sorted(
        glob.glob(os.path.join(dist_dir, f"carla-*-{version_tag}-*.whl"))
    )
    vendored = find_vendored_carla_api()
    paths = [vendored] if vendored else wheels[:1]
    paths.extend([os.path.join(python_api, "agents"), python_api])
    for path in paths:
        if path and path not in sys.path:
            sys.path.append(path)

    try:
        import carla  # type: ignore

        return carla
    except ImportError as exc:
        sys.stderr.write(
            "ERROR: 'carla' Python package not found. Set CARLA_ROOT to your "
            "CARLA install (the directory containing PythonAPI/), or "
            "CARLA_PYTHONAPI_ROOT to a vendored API tree, then retry. "
            f"({exc})\n"
        )
        sys.exit(1)


carla = import_carla()


# (road_id, section_id, lane_id) — stable across runs for the same Town.
LaneKey = Tuple[int, int, int]


def parse_args() -> argparse.Namespace:
    default_config = Path(__file__).resolve().parent.parent / "config" / "map_export.yaml"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config",
        type=Path,
        default=default_config,
        help=f"path to map_export.yaml (default: {default_config})",
    )
    parser.add_argument(
        "--map-dir",
        type=Path,
        required=True,
        help="the CARLA build's map folder, snu_taxi_offline_map/assets/<map>",
    )
    parser.add_argument(
        "--carla-build",
        default=os.environ.get("CARLA_ROOT", ""),
        help="CARLA package the server runs, recorded in lanes/metadata.yaml "
        "(default: $CARLA_ROOT)",
    )
    parser.add_argument(
        "--xodr",
        type=Path,
        default=None,
        help="extract from this OpenDRIVE file offline (carla.Map) instead of a live server",
    )
    return parser.parse_args()


def load_config(path: Path) -> dict:
    if not path.exists():
        raise FileNotFoundError(f"config not found: {path}")
    return yaml.safe_load(path.read_text())


def connect_to_carla(host: str, port: int, town: str):
    client = carla.Client(host, port)
    client.set_timeout(10.0)
    if town:
        return client.load_world(town)
    return client.get_world()


def lane_id_string(road_id: int, section_id: int, lane_id: int) -> str:
    # OpenDRIVE-derived id. Stable across runs for the same Town.
    return f"road{road_id}_sec{section_id}_lane{lane_id}"


def collect_lane_waypoints(
    carla_map,
    resolution_m: float,
    allowed_lane_types: set,
) -> Dict[LaneKey, list]:
    groups: Dict[LaneKey, list] = defaultdict(list)
    for waypoint in carla_map.generate_waypoints(resolution_m):
        if waypoint.lane_type not in allowed_lane_types:
            continue
        groups[(waypoint.road_id, waypoint.section_id, waypoint.lane_id)].append(
            waypoint
        )
    for waypoints in groups.values():
        waypoints.sort(key=lambda w: w.s)
    return groups


def ensure_travel_direction(waypoints: list) -> list:
    # Sort-by-s order may match either OpenDRIVE 's' increase or its reverse,
    # depending on lane_id sign. Reverse so the polyline points in the
    # direction the waypoint transforms face (= travel direction).
    #
    # Vote per segment instead of comparing waypoints[0]'s heading with the
    # first->last chord: on a lane that bends past ~180 deg (a U-shaped loop
    # road) the chord points against the travel direction and the whole lane
    # came out reversed, cutting it out of the successor graph.
    if len(waypoints) < 2:
        return waypoints
    score = 0.0
    for a, b in zip(waypoints, waypoints[1:]):
        fwd = a.transform.get_forward_vector()
        dx = b.transform.location.x - a.transform.location.x
        dy = b.transform.location.y - a.transform.location.y
        score += fwd.x * dx + fwd.y * dy
    if score >= 0.0:
        return waypoints
    return list(reversed(waypoints))


# Lane types that may be BRIDGED when looking for the left sibling: painted
# marking strips (RoadRunner exports them as ~1 m wide NONE lanes) and the
# zero-width Bidirectional markers at the logical road centre. Physical
# separators (Shoulder/Sidewalk/Border/Median/...) are NOT bridged — they
# terminate the neighbor search, so lanes across them stay unlinked.
_BRIDGEABLE_LANE_TYPES = {"NONE", "Bidirectional"}
# Max cumulative width of bridged strips per link. Protects against a wide
# NONE median being treated like a paint stripe.
_MAX_BRIDGE_WIDTH_M = 2.5


def left_neighbor_id(
    waypoints: list, allowed_lane_types: set
) -> str:
    # Sample at lane midpoint so curvature near endpoints doesn't bias the
    # lookup. Matching lane_id sign means same travel direction.
    #
    # TODO: carry wp.lane_change (OpenDRIVE roadMark laneChange) into Cat 1
    # once the map marks lane-change-allowed vs forbidden stretches. Solid
    # lines in the sim map are not honored here.
    #
    # RoadRunner maps can separate parallel driving lanes with ~1 m NONE
    # marking strips; walk across bridgeable strips (bounded by _MAX_BRIDGE_WIDTH_M) so those
    # lanes still link as neighbors. Anything non-bridgeable ends the search.
    mid = waypoints[len(waypoints) // 2]
    cur = mid
    bridged_width = 0.0
    for _ in range(8):
        left = cur.get_left_lane()
        if left is None:
            return ""
        if (mid.lane_id > 0) != (left.lane_id > 0):
            return ""
        if left.lane_type in allowed_lane_types:
            return lane_id_string(left.road_id, left.section_id, left.lane_id)
        if str(left.lane_type) not in _BRIDGEABLE_LANE_TYPES:
            return ""
        bridged_width += max(0.0, float(left.lane_width))
        if bridged_width > _MAX_BRIDGE_WIDTH_M:
            return ""
        cur = left
    return ""


def successor_ids(
    waypoints: list, allowed_lane_types: set, next_distance_m: float
) -> List[str]:
    own_id = lane_id_string(
        waypoints[-1].road_id, waypoints[-1].section_id, waypoints[-1].lane_id
    )
    seen: List[str] = []
    for nxt in waypoints[-1].next(next_distance_m):
        if nxt.lane_type not in allowed_lane_types:
            continue
        sid = lane_id_string(nxt.road_id, nxt.section_id, nxt.lane_id)
        if sid != own_id and sid not in seen:
            seen.append(sid)
    return seen


def lane_record(
    key: LaneKey,
    waypoints: list,
    allowed_lane_types: set,
    next_distance_m: float,
) -> dict:
    road_id, section_id, lane_id_num = key
    own_id = lane_id_string(road_id, section_id, lane_id_num)
    width = sum(w.lane_width for w in waypoints) / len(waypoints)
    # CARLA's world frame is left-handed (Unreal); ROS uses right-handed
    # with Y flipped. carla-ros-bridge applies this flip on every Pose /
    # Point it publishes, so to keep our asset in the same frame as the
    # rest of the stack we mirror that here. (Travel-direction sort uses
    # raw CARLA dx/dy, which is sign-invariant under the flip.)
    points = [
        [round(w.transform.location.x, 3), round(-w.transform.location.y, 3)]
        for w in waypoints
    ]
    rec = {
        "id": own_id,
        "width": round(width, 3),
        "points": points,
        "left_neighbor_id": left_neighbor_id(waypoints, allowed_lane_types),
        "successor_ids": successor_ids(
            waypoints, allowed_lane_types, next_distance_m
        ),
    }
    lane_type = str(waypoints[0].lane_type)
    if lane_type != "Driving":
        # Optional field (absent = Driving): route_planner routes Driving lanes
        # only; other types are neighbours (sibling candidates) of them.
        rec["lane_type"] = lane_type
    return rec


def collect_xodr_lane_waypoints(
    carla_map, resolution_m: float, type_names: set,
) -> Dict[LaneKey, list]:
    """Non-driving lanes (Shoulder, Parking, ...) sampled along the xodr.

    carla.Map.generate_waypoints() returns Driving lanes only, so lanes of
    the other included types are walked with get_waypoint_xodr every
    resolution_m along each road.
    """
    import xml.etree.ElementTree as ET
    groups: Dict[LaneKey, list] = defaultdict(list)
    want = {name.lower() for name in type_names}
    for road in ET.fromstring(carla_map.to_opendrive()).findall("road"):
        road_id, length = int(road.get("id")), float(road.get("length"))
        for section in road.find("lanes").findall("laneSection"):
            for side in ("left", "right"):
                el = section.find(side)
                if el is None:
                    continue
                for lane in el.findall("lane"):
                    if (lane.get("type") or "").lower() not in want:
                        continue
                    lane_id = int(lane.get("id"))
                    s = 0.0
                    while s <= length:
                        w = carla_map.get_waypoint_xodr(road_id, lane_id, s)
                        if w is not None:
                            groups[(w.road_id, w.section_id, w.lane_id)].append(w)
                        s += resolution_m
    for waypoints in groups.values():
        waypoints.sort(key=lambda w: w.s)
    return groups


def write_lanes_yaml(target: Path, lanes: List[dict]) -> None:
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(yaml.safe_dump({"lanes": lanes}, sort_keys=False))


def write_metadata(
    target: Path, config: dict, carla_build: str, lane_count: int
) -> None:
    meta = {
        "tool": "snu_taxi_offline_route/snu_taxi_offline_map/scripts/export_offline_map.py",
        "exported_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        "carla_build": Path(carla_build).name if carla_build else "unknown",
        "town": config["carla"].get("town", "") or "(live world)",
        "waypoint_resolution_m": float(
            config["extract"].get("waypoint_resolution_m", 2.0)),
        "include_lane_types": list(
            config["extract"].get("include_lane_types", ["Driving"])),
        "lanes": lane_count,
    }
    target.write_text(yaml.safe_dump(meta, sort_keys=False))


def validate_named_goals(goals_path: Path, lane_ids: set) -> List[str]:
    if not goals_path.is_file():
        return []
    data = yaml.safe_load(goals_path.read_text()) or {}
    missing: List[str] = []
    for goal in data.get("named_goals", []) or []:
        ref = goal.get("entry_lane_id", "")
        if ref and ref not in lane_ids:
            missing.append(f"goal '{goal.get('id', '?')}' -> lane '{ref}'")
    return missing


def main() -> int:
    args = parse_args()
    config = load_config(args.config)
    map_dir = args.map_dir.expanduser().resolve()

    if args.xodr:
        # Offline: the lane layer straight from the OpenDRIVE file (no server).
        carla_map = carla.Map(args.xodr.stem, args.xodr.read_text())
    else:
        world = connect_to_carla(
            config["carla"].get("host", "localhost"),
            int(config["carla"].get("port", 2000)),
            config["carla"].get("town", "") or "",
        )
        carla_map = world.get_map()

    allowed_lane_types = {
        getattr(carla.LaneType, name)
        for name in config["extract"].get("include_lane_types", ["Driving"])
    }
    resolution_m = float(config["extract"].get("waypoint_resolution_m", 2.0))
    next_distance_m = resolution_m * 1.5

    groups = collect_lane_waypoints(
        carla_map, resolution_m, allowed_lane_types
    )
    extra_types = {
        name for name in config["extract"].get("include_lane_types", ["Driving"])
        if name != "Driving"
    }
    if extra_types:
        for key, waypoints in collect_xodr_lane_waypoints(
                carla_map, resolution_m, extra_types).items():
            groups.setdefault(key, waypoints)

    lanes: List[dict] = []
    for key, waypoints in groups.items():
        if len(waypoints) < 2:
            continue
        ordered = ensure_travel_direction(waypoints)
        lanes.append(
            lane_record(key, ordered, allowed_lane_types, next_distance_m)
        )

    lanes_path = map_dir / "lanes" / "graph.yaml"
    write_lanes_yaml(lanes_path, lanes)
    write_metadata(
        map_dir / "lanes" / "metadata.yaml", config, args.carla_build, len(lanes))

    goals_path = map_dir / "goals" / "named.yaml"
    missing = validate_named_goals(goals_path, {lane["id"] for lane in lanes})
    if missing:
        sys.stderr.write(
            f"[WARN] {goals_path} references {len(missing)} lane id(s) "
            "not in extracted lanes:\n"
        )
        for entry in missing:
            sys.stderr.write(f"  {entry}\n")

    print(f"[OK] extracted {len(lanes)} lanes from CARLA to {lanes_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
