#!/usr/bin/env python3
"""Evaluate isolated noise specks in ROS 2 occupancy grid maps (.yaml + .pgm).

Supports single-map inspection and two-map before/after A/B comparison (e.g.,
extra_cloud_tag_filter_mask=0 vs 63 on offline rosbag replays).

Usage:
  python3 tools/dev/robot/eval_map_noise.py path/to/map.yaml
  python3 tools/dev/robot/eval_map_noise.py map_before.yaml map_after.yaml
"""

from __future__ import annotations

import collections
import os
import sys
from typing import Dict, List, Tuple

import yaml


def read_pgm(path: str) -> Tuple[int, int, int, bytes]:
    """Read binary (P5) or ASCII (P2) grayscale PGM without external imaging deps."""
    with open(path, "rb") as f:
        data = f.read()

    n = len(data)
    pos = 0

    def next_token() -> bytes:
        nonlocal pos
        while pos < n:
            b = data[pos : pos + 1]
            if b == b"#":
                while pos < n and data[pos : pos + 1] != b"\n":
                    pos += 1
            elif b in b" \t\r\n":
                pos += 1
            else:
                break
        start = pos
        while pos < n and data[pos : pos + 1] not in b" \t\r\n#":
            pos += 1
        return data[start:pos]

    magic = next_token()
    if magic not in (b"P5", b"P2"):
        raise ValueError(f"Unsupported PGM format {magic!r} in {path}")
    width = int(next_token())
    height = int(next_token())
    maxval = int(next_token())
    if maxval <= 0 or maxval > 255:
        raise ValueError(f"Unsupported PGM maxval={maxval} in {path}")

    if magic == b"P5":
        # Exactly one whitespace byte separates header maxval from binary raster.
        if pos < n and data[pos : pos + 1] in b" \t\r\n":
            pos += 1
        pixels = data[pos : pos + width * height]
        if len(pixels) != width * height:
            raise ValueError(
                f"Truncated P5 PGM {path}: expected {width * height} bytes, got {len(pixels)}"
            )
        return width, height, maxval, pixels

    vals = bytearray()
    for _ in range(width * height):
        vals.append(int(next_token()))
    return width, height, maxval, bytes(vals)


def analyze_map(yaml_path: str) -> Dict[str, float]:
    with open(yaml_path, "r", encoding="utf-8") as f:
        meta = yaml.safe_load(f) or {}

    image_rel = meta.get("image")
    if not image_rel:
        raise ValueError(f"Missing 'image' field in {yaml_path}")
    pgm_path = image_rel if os.path.isabs(image_rel) else os.path.join(os.path.dirname(yaml_path), image_rel)

    width, height, maxval, pixels = read_pgm(pgm_path)
    resolution = float(meta.get("resolution", 0.05))
    negate = int(meta.get("negate", 0))
    occ_thresh = float(meta.get("occupied_thresh", 0.65))
    free_thresh = float(meta.get("free_thresh", 0.25))

    occupied = bytearray(width * height)
    occ_count = 0
    free_count = 0
    unknown_count = 0

    for idx, val in enumerate(pixels):
        p_occ = (val / maxval) if negate else ((maxval - val) / maxval)
        if p_occ > occ_thresh:
            occupied[idx] = 1
            occ_count += 1
        elif p_occ < free_thresh:
            free_count += 1
        else:
            unknown_count += 1

    # 8-connected components over occupied cells.
    visited = bytearray(width * height)
    comp_sizes: List[int] = []
    q: collections.deque[int] = collections.deque()

    for idx in range(width * height):
        if not occupied[idx] or visited[idx]:
            continue
        visited[idx] = 1
        q.append(idx)
        size = 0
        while q:
            cur = q.popleft()
            size += 1
            cy, cx = divmod(cur, width)
            for dy in (-1, 0, 1):
                ny = cy + dy
                if ny < 0 or ny >= height:
                    continue
                row_off = ny * width
                for dx in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    nx = cx + dx
                    if 0 <= nx < width:
                        nidx = row_off + nx
                        if occupied[nidx] and not visited[nidx]:
                            visited[nidx] = 1
                            q.append(nidx)
        comp_sizes.append(size)

    cells_1 = sum(s for s in comp_sizes if s == 1)
    cells_2 = sum(s for s in comp_sizes if s == 2)
    cells_1_2 = cells_1 + cells_2
    cells_3_4 = sum(s for s in comp_sizes if 3 <= s <= 4)
    comps_1_2 = sum(1 for s in comp_sizes if s <= 2)
    largest = max(comp_sizes) if comp_sizes else 0
    speck_ratio = (100.0 * cells_1_2 / occ_count) if occ_count > 0 else 0.0

    return {
        "path": yaml_path,
        "width": width,
        "height": height,
        "resolution": resolution,
        "free_cells": free_count,
        "unknown_cells": unknown_count,
        "occ_cells": occ_count,
        "components": len(comp_sizes),
        "speck_1_cells": cells_1,
        "speck_2_cells": cells_2,
        "speck_1_2_cells": cells_1_2,
        "speck_1_2_comps": comps_1_2,
        "frag_3_4_cells": cells_3_4,
        "largest_comp": largest,
        "speck_1_2_pct": speck_ratio,
    }


def print_single(res: Dict[str, float]) -> None:
    print(f"=== Map Noise Report: {res['path']} ===")
    print(f"  Grid size         : {res['width']} x {res['height']} @ {res['resolution']:.3f} m/cell")
    print(
        f"  Cells (occ/free)  : occupied={res['occ_cells']}  free={res['free_cells']}  unknown={res['unknown_cells']}"
    )
    print(
        f"  1-2 cell specks   : {res['speck_1_2_cells']} cells ({res['speck_1_2_comps']} islands: "
        f"1-cell={res['speck_1_cells']}, 2-cell={res['speck_2_cells']}) = {res['speck_1_2_pct']:.1f}% of occupied"
    )
    print(
        f"  3-4 cell frags    : {res['frag_3_4_cells']} cells | total components={res['components']} | "
        f"largest wall={res['largest_comp']} cells"
    )


def main() -> int:
    if len(sys.argv) not in (2, 3) or sys.argv[1] in ("-h", "--help"):
        print(__doc__.strip())
        return 0 if len(sys.argv) == 2 and sys.argv[1] in ("-h", "--help") else 2

    if len(sys.argv) == 2:
        print_single(analyze_map(sys.argv[1]))
        return 0

    before = analyze_map(sys.argv[1])
    after = analyze_map(sys.argv[2])
    print_single(before)
    print("")
    print_single(after)

    b_sp = before["speck_1_2_cells"]
    a_sp = after["speck_1_2_cells"]
    red_pct = (100.0 * (b_sp - a_sp) / b_sp) if b_sp > 0 else 0.0
    print("\n=== A/B Denoising Delta (Before -> After) ===")
    print(f"  Occupied cells    : {before['occ_cells']} -> {after['occ_cells']} ({after['occ_cells'] - before['occ_cells']:+d})")
    print(
        f"  1-2 cell specks   : {b_sp} -> {a_sp} ({a_sp - b_sp:+d}, {red_pct:+.1f}% reduction)"
    )
    print(
        f"  Speck ratio       : {before['speck_1_2_pct']:.1f}% -> {after['speck_1_2_pct']:.1f}% "
        f"({after['speck_1_2_pct'] - before['speck_1_2_pct']:+.1f} pp)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
