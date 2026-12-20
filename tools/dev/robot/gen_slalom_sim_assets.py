#!/usr/bin/env python3
"""Generate deterministic RMUL2027 6m x 1m slalom simulation PCD and painted 2D PGM/YAML map.

Outputs (gitignored local simulation assets):
  - src/pb2025_sentry_nav/pb2025_nav_bringup/pcd/simulation/rmul2027_slalom.pcd
  - src/pb2025_sentry_nav/pb2025_nav_bringup/map/simulation/rmul2027_slalom_painted.{pgm,yaml}
"""

from __future__ import annotations

import math
import os
import struct
from typing import List, Tuple

WS_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
PCD_PATH = os.path.join(
    WS_ROOT,
    "src/pb2025_sentry_nav/pb2025_nav_bringup/pcd/simulation/rmul2027_slalom.pcd",
)
MAP_DIR = os.path.join(
    WS_ROOT,
    "src/pb2025_sentry_nav/pb2025_nav_bringup/map/simulation",
)
MAP_STEM = "rmul2027_slalom_painted"

# Exact arena geometry matching rmul2027_slalom_world.sdf
BOX_WALLS = [
    # (cx, cy, sx, sy, height)
    (3.0, -1.6, 10.4, 0.2, 2.0),   # south_wall
    (3.0, 6.6, 10.4, 0.2, 2.0),    # north_wall
    (-2.1, 2.5, 0.2, 8.4, 2.0),    # west_wall
    (8.1, 2.5, 0.2, 8.4, 2.0),     # east_wall
    (0.5, -1.35, 0.6, 0.3, 2.0),   # pilaster_a
    (7.85, 5.8, 0.3, 0.8, 2.0),    # pilaster_b
]

PYLONS = [
    (6.0, 1.0),
    (0.0, 2.0),
    (6.0, 3.0),
    (0.0, 4.0),
]
PYLON_HALF_SIDE = 0.11  # 0.22 m box rotated 45 deg
PYLON_HEIGHT = 0.80
PYLON_PAD_M = 0.08      # painted safety margin around each physical pylon

# 2D map raster params
RES = 0.05
WIDTH = 220
HEIGHT = 180
ORIGIN_X = -2.5
ORIGIN_Y = -2.0

# 4 horizontal 2-px (0.10 m) virtual barriers forcing exact S-curve wrap around each pylon
BARRIERS = [
    (-2.1, 6.0, 0.95, 1.05),  # force wrap right of pylon_1 (6, 1)
    (0.0, 8.1, 1.95, 2.05),   # force wrap left of pylon_2 (0, 2)
    (-2.1, 6.0, 2.95, 3.05),  # force wrap right of pylon_3 (6, 3)
    (0.0, 8.1, 3.95, 4.05),   # force wrap left of pylon_4 (0, 4)
]


def sample_box_faces(
    cx: float, cy: float, sx: float, sy: float, height: float, step: float = 0.05
) -> List[Tuple[float, float, float]]:
    pts: List[Tuple[float, float, float]] = []
    hx, hy = sx * 0.5, sy * 0.5
    nz = max(1, int(round(height / step)))
    nx = max(1, int(round(sx / step)))
    ny = max(1, int(round(sy / step)))

    zs = [k * height / nz for k in range(nz + 1)]
    xs = [cx - hx + i * sx / nx for i in range(nx + 1)]
    ys = [cy - hy + j * sy / ny for j in range(ny + 1)]

    for z in zs:
        for x in xs:
            pts.append((x, cy - hy, z))
            pts.append((x, cy + hy, z))
        for y in ys[1:-1]:
            pts.append((cx - hx, y, z))
            pts.append((cx + hx, y, z))
    return pts


def sample_rotated_pylon(
    px: float, py: float, half_side: float, height: float, step: float = 0.05
) -> List[Tuple[float, float, float]]:
    pts: List[Tuple[float, float, float]] = []
    c = math.cos(math.pi / 4.0)
    s = math.sin(math.pi / 4.0)
    side = half_side * 2.0
    ns = max(1, int(round(side / step)))
    nz = max(1, int(round(height / step)))
    local_coords = [-half_side + i * side / ns for i in range(ns + 1)]
    zs = [k * height / nz for k in range(nz + 1)]

    perimeter_local: List[Tuple[float, float]] = []
    for u in local_coords:
        perimeter_local.append((u, -half_side))
        perimeter_local.append((u, half_side))
    for v in local_coords[1:-1]:
        perimeter_local.append((-half_side, v))
        perimeter_local.append((half_side, v))

    for z in zs:
        for lx, ly in perimeter_local:
            wx = px + c * lx - s * ly
            wy = py + s * lx + c * ly
            pts.append((wx, wy, z))
    return pts


def write_binary_pcd(path: str, pts: List[Tuple[float, float, float]]) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    n = len(pts)
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z\n"
        "SIZE 4 4 4\n"
        "TYPE F F F\n"
        "COUNT 1 1 1\n"
        f"WIDTH {n}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {n}\n"
        "DATA binary\n"
    ).encode("ascii")
    buf = bytearray(header)
    for x, y, z in pts:
        buf.extend(struct.pack("<fff", x, y, z))
    with open(path, "wb") as f:
        f.write(buf)


def in_rotated_square(x: float, y: float, cx: float, cy: float, half_side: float) -> bool:
    dx = x - cx
    dy = y - cy
    c = math.cos(math.pi / 4.0)
    s = math.sin(math.pi / 4.0)
    lx = abs(c * dx + s * dy)
    ly = abs(-s * dx + c * dy)
    return lx <= half_side and ly <= half_side


def generate_map(map_dir: str, stem: str) -> Tuple[str, str]:
    os.makedirs(map_dir, exist_ok=True)
    pgm_path = os.path.join(map_dir, f"{stem}.pgm")
    yaml_path = os.path.join(map_dir, f"{stem}.yaml")

    pixels = bytearray([205] * (WIDTH * HEIGHT))
    for py_img in range(HEIGHT):
        # Row 0 is top of image (max world y)
        wy = ORIGIN_Y + (HEIGHT - 1 - py_img + 0.5) * RES
        row_off = py_img * WIDTH
        for px_img in range(WIDTH):
            wx = ORIGIN_X + (px_img + 0.5) * RES
            val = 205
            # Free interior
            if -2.0 <= wx <= 8.0 and -1.5 <= wy <= 6.5:
                val = 254
            # Outer walls & pilasters
            for cx, cy, sx, sy, _ in BOX_WALLS:
                if abs(wx - cx) <= sx * 0.5 and abs(wy - cy) <= sy * 0.5:
                    val = 0
                    break
            # Physical pylons + safety margin
            if val != 0:
                for ppx, ppy in PYLONS:
                    if in_rotated_square(wx, wy, ppx, ppy, PYLON_HALF_SIDE + PYLON_PAD_M):
                        val = 0
                        break
            # 4 painted virtual barriers (2D map only; NOT in PCD)
            if val != 0:
                for x0, x1, y0, y1 in BARRIERS:
                    if x0 <= wx <= x1 and y0 <= wy <= y1:
                        val = 0
                        break
            pixels[row_off + px_img] = val

    with open(pgm_path, "wb") as f:
        f.write(f"P5\n{WIDTH} {HEIGHT}\n255\n".encode("ascii"))
        f.write(pixels)

    with open(yaml_path, "w", encoding="utf-8") as f:
        f.write(
            f"image: {stem}.pgm\n"
            "mode: trinary\n"
            f"resolution: {RES}\n"
            f"origin: [{ORIGIN_X}, {ORIGIN_Y}, 0.0]\n"
            "negate: 0\n"
            "occupied_thresh: 0.65\n"
            "free_thresh: 0.25\n"
        )
    return pgm_path, yaml_path


def main() -> None:
    pts: List[Tuple[float, float, float]] = []
    for cx, cy, sx, sy, h in BOX_WALLS:
        pts.extend(sample_box_faces(cx, cy, sx, sy, h, step=0.05))
    for px, py in PYLONS:
        pts.extend(sample_rotated_pylon(px, py, PYLON_HALF_SIDE, PYLON_HEIGHT, step=0.05))
    # Sparse ground plane z=0.0 at 0.15 m spacing
    x = -2.0
    while x <= 8.0 + 1e-6:
        y = -1.5
        while y <= 6.5 + 1e-6:
            pts.append((x, y, 0.0))
            y += 0.15
        x += 0.15

    write_binary_pcd(PCD_PATH, pts)
    pgm_path, yaml_path = generate_map(MAP_DIR, MAP_STEM)
    print(f"Generated PCD : {PCD_PATH} ({len(pts)} pts, {os.path.getsize(PCD_PATH)} bytes)")
    print(f"Generated PGM : {pgm_path} ({WIDTH}x{HEIGHT} @ {RES}m, {os.path.getsize(pgm_path)} bytes)")
    print(f"Generated YAML: {yaml_path}")


if __name__ == "__main__":
    main()
