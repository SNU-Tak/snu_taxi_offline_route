#!/usr/bin/env python3
"""visualize_offline_map.py — Render the previews of an offline map folder.

A map folder is one map directory under snu_taxi_offline_map/assets
(snu_taxi_offline_map/assets/<map>/). Everything is in the map frame (x forward,
y left; CARLA's y flipped).

  lanes/preview.png     lane centerlines with travel-direction arrows + named goals
  overview.png          the same at the folder root

Requires matplotlib, PyYAML.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Optional

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import yaml  # noqa: E402

def load_yaml(path: Path) -> Optional[dict]:
    return (yaml.safe_load(path.read_text()) or {}) if path.is_file() else None


def new_axes(title: str):
    fig, ax = plt.subplots(figsize=(12, 12))
    ax.set_aspect("equal")
    ax.set_title(title, fontsize=10)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.grid(True, linewidth=0.3, alpha=0.4)
    return fig, ax


def save(fig, path: Path) -> None:
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f"[OK] wrote {path}")


def draw_lanes(ax, lanes: list) -> None:
    for lane in lanes:
        points = lane.get("points") or []
        if len(points) < 2:
            continue
        xs = [p[0] for p in points]
        ys = [p[1] for p in points]
        ax.plot(xs, ys, "-", linewidth=0.7, color="tab:green")
        mid = len(points) // 2
        ax.annotate("", xy=(xs[mid], ys[mid]),
                    xytext=(xs[mid - 1], ys[mid - 1]),
                    arrowprops=dict(arrowstyle="->", color="tab:green", lw=0.7))


def draw_goals(ax, goals: list) -> None:
    for goal in goals:
        pos = goal.get("position") or []
        if len(pos) < 2:
            continue
        ax.plot(pos[0], pos[1], "o", markersize=7, markerfacecolor="tab:red",
                markeredgecolor="black")
        ax.text(pos[0], pos[1], f"  {goal.get('id', '?')}", fontsize=8,
                color="tab:red", va="center")


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("map_dir", type=Path,
                        help="map folder, snu_taxi_offline_map/assets/<map>")
    args = parser.parse_args()
    root = args.map_dir.expanduser().resolve()
    if not root.is_dir():
        sys.stderr.write(f"ERROR: map folder not found: {root}\n")
        return 1
    name = root.name

    lanes = (load_yaml(root / "lanes" / "graph.yaml") or {}).get("lanes")
    goals = (load_yaml(root / "goals" / "named.yaml") or {}).get("named_goals")

    if lanes:
        fig, ax = new_axes(f"{name}\nlanes ({len(lanes)})")
        draw_lanes(ax, lanes)
        draw_goals(ax, goals or [])
        save(fig, root / "lanes" / "preview.png")

    fig, ax = new_axes(f"{name}\noverview")
    draw_lanes(ax, lanes or [])
    draw_goals(ax, goals or [])
    save(fig, root / "overview.png")
    return 0


if __name__ == "__main__":
    sys.exit(main())
