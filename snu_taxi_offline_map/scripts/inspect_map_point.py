#!/usr/bin/env python3
"""Inspect coordinates on an offline map (one map folder under snu_taxi_offline_map/assets).

Examples (BUILD = a folder name under snu_taxi_offline_map/assets, or a path to one):
  ros2 run snu_taxi_offline_map inspect_map_point.py BUILD --query 72.6 -81.1
  ros2 run snu_taxi_offline_map inspect_map_point.py BUILD --show
  ros2 run snu_taxi_offline_map inspect_map_point.py BUILD --query 72.6 -81.1 --output /tmp/map.png
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path
from typing import Iterable, Optional

import yaml


# A map is one folder under the snu_taxi_offline_map package's assets/
# (assets/<map>/); the lane layer sits at a fixed path inside it.
LANES_FILE = Path("lanes") / "graph.yaml"


def _offline_maps_roots() -> list[Path]:
    """Where a bare map name is looked up: the snu_taxi_offline_map package's assets/.

    Under `ros2 run` that is <ws>/install/snu_taxi_offline_map/share/snu_taxi_offline_map/assets;
    ./assets is the fallback for running the script from the package source.
    """
    roots: list[Path] = []
    try:
        from ament_index_python.packages import get_package_share_directory
        roots.append(Path(get_package_share_directory("snu_taxi_offline_map")) / "assets")
    except Exception:
        pass
    roots.append(Path(__file__).resolve().parent.parent / "assets")
    return roots


def resolve_map_dir(raw: Path) -> Path:
    """A map folder given as a path, or as a bare map name under snu_taxi_offline_map/assets."""
    raw = Path(raw).expanduser()
    candidates = [raw]
    if not raw.is_absolute():
        candidates += [root / raw for root in _offline_maps_roots()]
    for candidate in candidates:
        if (candidate / LANES_FILE).is_file():
            return candidate.resolve()
    raise FileNotFoundError(
        f"no {LANES_FILE} in any of: " + ", ".join(str(c) for c in candidates))


def load_yaml(path: Path) -> dict:
    return yaml.safe_load(path.read_text()) or {}


def load_lanes(map_dir: Path) -> tuple[dict, list[dict]]:
    lanes_data = load_yaml(map_dir / LANES_FILE)
    return {"map_id": map_dir.name}, lanes_data.get("lanes", []) or []


def iter_segments(lanes: Iterable[dict]):
    for lane in lanes:
        points = lane.get("points") or []
        for idx in range(len(points) - 1):
            ax, ay = points[idx][0], points[idx][1]
            bx, by = points[idx + 1][0], points[idx + 1][1]
            yield lane, idx, float(ax), float(ay), float(bx), float(by)


def nearest_lane(lanes: list[dict], x: float, y: float) -> dict:
    best = None
    best_d2 = float("inf")
    for lane, idx, ax, ay, bx, by in iter_segments(lanes):
        vx = bx - ax
        vy = by - ay
        seg_len2 = vx * vx + vy * vy
        if seg_len2 <= 1e-9:
            t = 0.0
        else:
            t = max(0.0, min(1.0, ((x - ax) * vx + (y - ay) * vy) / seg_len2))
        px = ax + t * vx
        py = ay + t * vy
        dx = x - px
        dy = y - py
        d2 = dx * dx + dy * dy
        if d2 < best_d2:
            yaw = math.atan2(vy, vx)
            best_d2 = d2
            best = {
                "lane": lane,
                "segment_index": idx,
                "projected_x": px,
                "projected_y": py,
                "distance": math.sqrt(d2),
                "yaw_rad": yaw,
                "yaw_deg": math.degrees(yaw),
            }
    if best is None:
        raise RuntimeError("no lane segments found")
    return best


def yaw_to_quat_z_w(yaw: float) -> tuple[float, float]:
    half = yaw * 0.5
    return math.sin(half), math.cos(half)


def print_report(map_info: dict, lanes: list[dict], x: float, y: float, ego: str) -> None:
    hit = nearest_lane(lanes, x, y)
    lane = hit["lane"]
    qz, qw = yaw_to_quat_z_w(hit["yaw_rad"])

    print(f"map_id: {map_info.get('map_id', '?')}")
    print(f"query_map_xy: x={x:.3f}, y={y:.3f}")
    print(f"carla_world_xy_equivalent: x={x:.3f}, y={-y:.3f}")
    print(
        "nearest_lane: "
        f"id={lane.get('id', '?')}, distance={hit['distance']:.3f} m, "
        f"segment={hit['segment_index']}, projected=({hit['projected_x']:.3f}, "
        f"{hit['projected_y']:.3f}), yaw={hit['yaw_rad']:.6f} rad "
        f"({hit['yaw_deg']:.1f} deg)"
    )
    print(f"lane_width: {float(lane.get('width', 0.0)):.3f} m")
    print(f"left_neighbor_id: {lane.get('left_neighbor_id', '') or '<none>'}")
    successors = lane.get("successor_ids") or []
    print(f"successor_ids: {', '.join(successors) if successors else '<none>'}")

    print("\nstart launch args:")
    print(
        f"  spawn_x:={hit['projected_x']:.3f} "
        f"spawn_y:={hit['projected_y']:.3f} "
        f"spawn_yaw:={hit['yaw_rad']:.6f} "
        "snap_spawn_to_map:=false"
    )

    print("\ngoal publish command:")
    goal_msg = (
        "{named_goal_id: '', pose: {header: {frame_id: 'map'}, "
        "pose: {position: {x: %.3f, y: %.3f, z: 0.0}, "
        "orientation: {z: %.8f, w: %.8f}}}}"
        % (x, y, qz, qw)
    )
    print(
        "  ros2 topic pub --once "
        f"/route_planner/{ego}/goal_request "
        f"snu_taxi_interfaces/msg/GoalRequest \"{goal_msg}\""
    )


def draw_map(
    map_info: dict,
    lanes: list[dict],
    query: Optional[tuple[float, float]],
    output: Optional[Path],
    show: bool,
    labels: bool,
    ego: str,
) -> None:
    try:
        import matplotlib.pyplot as plt
    except ImportError as exc:
        raise RuntimeError("matplotlib is required for --show/--output") from exc

    fig, ax = plt.subplots(figsize=(12, 12))
    ax.set_aspect("equal")
    ax.set_title(f"{map_info.get('map_id', '?')} coordinate inspector")
    ax.set_xlabel("map x [m]")
    ax.set_ylabel("map y [m]")
    ax.grid(True, linewidth=0.3, alpha=0.4)

    for lane in lanes:
        points = lane.get("points") or []
        if len(points) < 2:
            continue
        xs = [p[0] for p in points]
        ys = [p[1] for p in points]
        ax.plot(xs, ys, "-", linewidth=0.6, color="0.35")
        mid = len(points) // 2
        if labels:
            ax.text(xs[mid], ys[mid], lane.get("id", "?"), fontsize=3.0, color="0.2")

    if query is not None:
        x, y = query
        hit = nearest_lane(lanes, x, y)
        ax.plot(x, y, "ro", markersize=5)
        ax.plot(hit["projected_x"], hit["projected_y"], "bo", markersize=4)
        ax.annotate(
            f"({x:.2f}, {y:.2f})\n{hit['lane'].get('id', '?')}",
            xy=(x, y),
            xytext=(8, 8),
            textcoords="offset points",
            fontsize=8,
            color="tab:red",
        )

    def on_click(event) -> None:
        if event.inaxes != ax or event.xdata is None or event.ydata is None:
            return
        x = float(event.xdata)
        y = float(event.ydata)
        print("\n--- click ---")
        print_report(map_info, lanes, x, y, ego)
        sys.stdout.flush()

    if show:
        fig.canvas.mpl_connect("button_press_event", on_click)
    if output is not None:
        output.parent.mkdir(parents=True, exist_ok=True)
        fig.tight_layout()
        fig.savefig(output)
        print(f"[OK] wrote {output}")
    if show:
        plt.show()
    plt.close(fig)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "map_dir",
        type=Path,
        help="map folder (snu_taxi_offline_map/assets/<map>) or bare build name",
    )
    parser.add_argument(
        "--query",
        nargs=2,
        type=float,
        metavar=("X", "Y"),
        help="map-frame coordinate to inspect",
    )
    parser.add_argument("--show", action="store_true", help="open an interactive map; click to print coordinates")
    parser.add_argument("--output", type=Path, help="write a plotted map image")
    parser.add_argument("--labels", action="store_true", help="draw lane id labels")
    parser.add_argument("--ego-role-name", default="ego_vehicle", help="ego role name used in printed ROS commands")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    map_dir = resolve_map_dir(args.map_dir)
    map_info, lanes = load_lanes(map_dir)
    query = tuple(args.query) if args.query else None

    print(f"map_dir: {map_dir}")
    print(f"lanes: {len(lanes)}")
    if query is not None:
        print_report(map_info, lanes, query[0], query[1], args.ego_role_name)

    if args.show or args.output:
        draw_map(
            map_info,
            lanes,
            query,
            args.output,
            args.show,
            args.labels,
            args.ego_role_name,
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
