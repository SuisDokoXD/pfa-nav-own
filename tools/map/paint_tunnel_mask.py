#!/usr/bin/env python3
"""Interactive grid-based map & tunnel zone painter for ROS 2 2D occupancy maps.

After building a 2D map (<name>.yaml + <name>.pgm), run this tool to:
  1) Paint tunnel zones -> saves companion <name>_tunnel_mask.pgm + .yaml
     (does NOT modify <name>.pgm and preserves route_contract map_id);
  2) Optionally edit the base map directly (erase stray obstacles to white 254
     or draw virtual walls to black 0, replacing external GIMP) with automatic
     timestamped .pgm backup and explicit map_id change confirmation.

Usage:
    python3 tools/map/paint_tunnel_mask.py --map path/to/game.yaml
    python3 tools/map/paint_tunnel_mask.py path/to/game.yaml

Prior-map navigation (slam:=False, use_tunnel_align:=True) automatically
discovers <name>_tunnel_mask.yaml and publishes it to `tunnel_mask_map`.
"""

import argparse
import os
import shutil
import sys
import time
from collections import deque
from pathlib import Path

import numpy as np
import yaml
from PIL import Image


def load_map_yaml(yaml_path: Path):
    """Load a ROS 2 map YAML + its raster image as uint8 grayscale (H, W)."""
    yaml_path = Path(yaml_path).resolve()
    with open(yaml_path, "r", encoding="utf-8") as f:
        meta = yaml.safe_load(f)
    if not isinstance(meta, dict) or "image" not in meta or "resolution" not in meta:
        raise ValueError(f"Invalid ROS map YAML: {yaml_path}")
    img_path = Path(meta["image"])
    if not img_path.is_absolute():
        img_path = (yaml_path.parent / img_path).resolve()
    img = Image.open(img_path).convert("L")
    arr = np.array(img, dtype=np.uint8)
    return meta, img_path, arr


def default_mask_yaml_path(map_yaml_path: Path) -> Path:
    map_yaml_path = Path(map_yaml_path).resolve()
    return map_yaml_path.parent / f"{map_yaml_path.stem}_tunnel_mask.yaml"


def default_pcd_path(map_yaml_path: Path):
    """Auto-discover companion 3D PCD map for a 2D ROS map YAML."""
    map_yaml_path = Path(map_yaml_path).resolve()
    candidates = []
    if len(map_yaml_path.parents) >= 3:
        candidates.append(
            map_yaml_path.parents[2] / "pcd" / map_yaml_path.parent.name / f"{map_yaml_path.stem}.pcd"
        )
    candidates.append(map_yaml_path.with_suffix(".pcd"))
    for cand in candidates:
        if cand.is_file():
            return cand
    return None


def default_pcd_pose(map_yaml_path: Path) -> list:
    """Auto-read `old_lidar_pose` from sibling bringup nav2_params_new_sentry.yaml if present."""
    map_yaml_path = Path(map_yaml_path).resolve()
    if len(map_yaml_path.parents) < 3:
        return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    cfg_path = (
        map_yaml_path.parents[2]
        / "config"
        / map_yaml_path.parent.name
        / "nav2_params_new_sentry.yaml"
    )
    if not cfg_path.is_file():
        return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    try:
        with open(cfg_path, "r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f) or {}
        for node_name in ("prior_pcd_publisher", "small_gicp_relocalization"):
            node_cfg = cfg.get(node_name) or {}
            params = node_cfg.get("ros__parameters") or {}
            pose = params.get("old_lidar_pose")
            if isinstance(pose, (list, tuple)) and len(pose) >= 6:
                return [float(v) for v in pose[:6]]
    except Exception:
        pass
    return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]


def _transform_xyz_pose(xyz: np.ndarray, pose6) -> np.ndarray:
    """Apply rigid [x, y, z, roll, pitch, yaw] transform matching prior_pcd_publisher.py."""
    if xyz.size == 0 or not pose6 or len(pose6) < 6:
        return xyz
    tx, ty, tz, roll, pitch, yaw = [float(v) for v in pose6[:6]]
    if all(abs(v) < 1e-12 for v in (tx, ty, tz, roll, pitch, yaw)):
        return xyz
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float32)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float32)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float32)
    rot = rz @ ry @ rx
    out = xyz @ rot.T
    out[:, 0] += np.float32(tx)
    out[:, 1] += np.float32(ty)
    out[:, 2] += np.float32(tz)
    return out


def _pcd_scalar_dtype(type_ch: str, size_b: int):
    t = type_ch.upper()
    if t == "F":
        if size_b == 4:
            return "<f4"
        if size_b == 8:
            return "<f8"
    elif t == "I":
        if size_b in (1, 2, 4, 8):
            return f"<i{size_b}"
    elif t == "U":
        if size_b in (1, 2, 4, 8):
            return f"<u{size_b}"
    raise ValueError(f"Unsupported PCD field type/size: {type_ch}/{size_b}")


def load_pcd_xyz(pcd_path: Path, pose6=None) -> np.ndarray:
    """Load finite (N, 3) float32 XYZ points from a binary or ASCII PCD file."""
    pcd_path = Path(pcd_path).resolve()
    header = {}
    with open(pcd_path, "rb") as f:
        while True:
            raw = f.readline()
            if not raw:
                raise ValueError(f"Truncated PCD header: {pcd_path}")
            line = raw.decode("ascii", errors="ignore").strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            key = parts[0].upper()
            header[key] = parts[1:]
            if key == "DATA":
                break
        data_mode = (header.get("DATA") or [""])[0].lower()
        fields = header.get("FIELDS") or []
        sizes = [int(v) for v in (header.get("SIZE") or [])]
        types = header.get("TYPE") or ["F"] * len(fields)
        counts = [int(v) for v in (header.get("COUNT") or ["1"] * len(fields))]
        if not fields or len(fields) != len(sizes):
            raise ValueError(f"Invalid PCD header fields in {pcd_path}")
        if len(types) != len(fields):
            raise ValueError(f"PCD TYPE length mismatch in {pcd_path}")
        if len(counts) != len(fields):
            counts = [1] * len(fields)
        n_pts = int((header.get("POINTS") or ["0"])[0])
        if n_pts <= 0:
            w = int((header.get("WIDTH") or ["0"])[0])
            h = int((header.get("HEIGHT") or ["1"])[0])
            n_pts = max(0, w * h)
        if not all(axis in fields for axis in ("x", "y", "z")):
            raise ValueError(f"PCD missing x/y/z fields: {fields}")

        if data_mode == "binary":
            dtype_fields = []
            used_names = set()
            for idx, (fname, sz, tp, cnt) in enumerate(zip(fields, sizes, types, counts)):
                name = fname if fname not in used_names else f"_{fname}_{idx}"
                used_names.add(name)
                sdt = _pcd_scalar_dtype(tp, sz)
                dtype_fields.append((name, sdt) if cnt == 1 else (name, sdt, (cnt,)))
            rec_dtype = np.dtype(dtype_fields)
            payload = f.read()
            max_pts = len(payload) // rec_dtype.itemsize
            use_pts = min(n_pts, max_pts) if n_pts > 0 else max_pts
            arr = np.frombuffer(payload, dtype=rec_dtype, count=use_pts)
            xyz = np.column_stack((arr["x"], arr["y"], arr["z"])).astype(np.float32, copy=False)
        elif data_mode == "ascii":
            ix, iy, iz = fields.index("x"), fields.index("y"), fields.index("z")
            col_offsets = []
            cur = 0
            for cnt in counts:
                col_offsets.append(cur)
                cur += cnt
            mat = np.loadtxt(f, dtype=np.float32, ndmin=2)
            xyz = mat[:, [col_offsets[ix], col_offsets[iy], col_offsets[iz]]].copy()
        else:
            raise ValueError(f"Unsupported PCD DATA mode '{data_mode}' in {pcd_path}")

    finite = np.all(np.isfinite(xyz), axis=1)
    xyz = xyz[finite]
    if pose6 is not None:
        xyz = _transform_xyz_pose(xyz, pose6)
    return xyz


def _world_to_grid(
    xyz: np.ndarray,
    h: int,
    w: int,
    origin_x: float,
    origin_y: float,
    res: float,
    origin_yaw: float = 0.0,
):
    """Project 3D world XYZ points into 2D map image indices (ix, iy, in_bounds)."""
    dx = xyz[:, 0] - np.float32(origin_x)
    dy = xyz[:, 1] - np.float32(origin_y)
    if abs(float(origin_yaw)) > 1e-9:
        c = np.float32(np.cos(-float(origin_yaw)))
        s = np.float32(np.sin(-float(origin_yaw)))
        lx = dx * c - dy * s
        ly = dx * s + dy * c
    else:
        lx = dx
        ly = dy
    ix = np.floor(lx / np.float32(res)).astype(np.int32)
    gy = np.floor(ly / np.float32(res)).astype(np.int32)
    iy = (h - 1) - gy
    in_bounds = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
    return ix, iy, in_bounds


def estimate_pcd_floor_z(
    xyz: np.ndarray,
    base_arr=None,
    origin_x: float = 0.0,
    origin_y: float = 0.0,
    res: float = 0.05,
    origin_yaw: float = 0.0,
) -> float:
    """Estimate ground plane Z from a 2 cm histogram lowest prominent peak.

    When ``base_arr`` is provided, computes per-cell minimum Z over 2D-free cells
    (``base_arr >= 230``) so walls, ceilings, and clutter do not bias the peak.
    """
    if xyz.size == 0:
        return 0.0
    if base_arr is not None and res > 1e-9 and base_arr.ndim == 2:
        h, w = base_arr.shape
        ix, iy, in_bounds = _world_to_grid(
            xyz, h, w, origin_x, origin_y, res, origin_yaw=origin_yaw
        )
        if np.any(in_bounds):
            ix_b = ix[in_bounds]
            iy_b = iy[in_bounds]
            zs_b = xyz[in_bounds, 2]
            free_hit = base_arr[iy_b, ix_b] >= 230
            if int(np.count_nonzero(free_hit)) >= 50:
                cell_min = np.full((h, w), np.inf, dtype=np.float32)
                np.minimum.at(cell_min, (iy_b[free_hit], ix_b[free_hit]), zs_b[free_hit])
                cvals = cell_min[np.isfinite(cell_min)]
                band = cvals[(cvals >= -0.55) & (cvals <= 0.55)]
                if band.size >= 50:
                    bins = np.arange(-0.55, 0.57, 0.02, dtype=np.float32)
                    hist, edges = np.histogram(band, bins=bins)
                    max_h = int(hist.max())
                    if max_h >= 10:
                        prom_thresh = max(10, int(0.55 * max_h))
                        peak_indices = np.where(hist >= prom_thresh)[0]
                        peak_idx = int(peak_indices[0])
                        return float(0.5 * (edges[peak_idx] + edges[peak_idx + 1]))

    zs = xyz[:, 2]
    band = zs[(zs >= -0.6) & (zs <= 0.4)]
    if band.size >= 200:
        bins = np.arange(-0.6, 0.42, 0.02, dtype=np.float32)
        hist, edges = np.histogram(band, bins=bins)
        peak_idx = int(np.argmax(hist))
        if hist[peak_idx] >= 20:
            return float(0.5 * (edges[peak_idx] + edges[peak_idx + 1]))
    return float(np.percentile(zs, 5))


def estimate_local_floor_z_grid(
    xyz_in: np.ndarray,
    base_arr: np.ndarray,
    ix: np.ndarray,
    iy: np.ndarray,
    res: float,
    global_floor_z: float,
    step_1cell_m: float = 0.085,
    step_2cell_m: float = 0.11,
    inpaint_radius_m: float = 1.2,
):
    """Estimate a continuous local ground height grid ``z_floor(y, x)``.

    Starts from ``base_arr >= 230`` cells near ``global_floor_z`` and grows strictly
    across smoothly connected floor/ramp/highland cells via BFS so walls and suspended
    tunnel beams are never climbed. Unobserved interior holes (e.g. under tunnel beams)
    are smoothly inpainted from surrounding reached ground cells.
    """
    h, w = base_arr.shape
    cell_min_z = np.full((h, w), np.inf, dtype=np.float32)
    zs = xyz_in[:, 2]
    keep = (zs >= np.float32(global_floor_z - 0.60)) & (zs <= np.float32(global_floor_z + 2.00))
    if np.any(keep):
        np.minimum.at(cell_min_z, (iy[keep], ix[keep]), zs[keep])
    has_pt = np.isfinite(cell_min_z)

    seed_mask = has_pt & (base_arr >= 230) & (np.abs(cell_min_z - np.float32(global_floor_z)) <= 0.12)
    if int(np.count_nonzero(seed_mask)) < 20:
        seed_mask = has_pt & (np.abs(cell_min_z - np.float32(global_floor_z)) <= 0.12)

    ground_z = np.full((h, w), np.nan, dtype=np.float32)
    ground_known = np.zeros((h, w), dtype=bool)
    q = deque()
    for sy, sx in zip(*np.where(seed_mask)):
        sy_i, sx_i = int(sy), int(sx)
        ground_known[sy_i, sx_i] = True
        ground_z[sy_i, sx_i] = cell_min_z[sy_i, sx_i]
        q.append((sy_i, sx_i))

    # 8-connected step-by-step growth along continuous ground/ramps, with safe 2-cell bridging
    # across sparse LiDAR floor rings (never leaping across vertical walls or beam steps).
    n1 = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
    n2 = [
        (dy, dx)
        for dy in range(-2, 3)
        for dx in range(-2, 3)
        if max(abs(dy), abs(dx)) == 2
    ]
    step1 = float(step_1cell_m)
    step2 = float(step_2cell_m)
    while q:
        cy, cx = q.popleft()
        gz = float(ground_z[cy, cx])
        for dy, dx in n1:
            ny, nx = cy + dy, cx + dx
            if 0 <= ny < h and 0 <= nx < w and not ground_known[ny, nx] and has_pt[ny, nx]:
                nz = float(cell_min_z[ny, nx])
                if abs(nz - gz) <= step1:
                    ground_known[ny, nx] = True
                    ground_z[ny, nx] = nz
                    q.append((ny, nx))
        for dy, dx in n2:
            ny, nx = cy + dy, cx + dx
            if 0 <= ny < h and 0 <= nx < w and not ground_known[ny, nx] and has_pt[ny, nx]:
                my = cy + (1 if dy > 0 else (-1 if dy < 0 else 0))
                mx = cx + (1 if dx > 0 else (-1 if dx < 0 else 0))
                if has_pt[my, mx] and abs(float(cell_min_z[my, mx]) - gz) > step2:
                    continue
                nz = float(cell_min_z[ny, nx])
                if abs(nz - gz) <= step2:
                    ground_known[ny, nx] = True
                    ground_z[ny, nx] = nz
                    q.append((ny, nx))

    ground_reached = ground_known.copy()
    filled_z = np.where(ground_known, ground_z, np.float32(0.0))
    max_iters = max(12, int(np.ceil(float(inpaint_radius_m) / max(res, 1e-6))))
    for _ in range(max_iters):
        missing = ~ground_reached
        if not np.any(missing):
            break
        val_pad = np.pad(filled_z, 1, mode="constant", constant_values=0.0)
        cnt_pad = np.pad(ground_reached.astype(np.float32), 1, mode="constant", constant_values=0.0)
        val_sum = (
            val_pad[:-2, :-2] + val_pad[:-2, 1:-1] + val_pad[:-2, 2:]
            + val_pad[1:-1, :-2] + val_pad[1:-1, 2:]
            + val_pad[2:, :-2] + val_pad[2:, 1:-1] + val_pad[2:, 2:]
        )
        cnt_sum = (
            cnt_pad[:-2, :-2] + cnt_pad[:-2, 1:-1] + cnt_pad[:-2, 2:]
            + cnt_pad[1:-1, :-2] + cnt_pad[1:-1, 2:]
            + cnt_pad[2:, :-2] + cnt_pad[2:, 1:-1] + cnt_pad[2:, 2:]
        )
        upd = missing & (cnt_sum > 0.0)
        if not np.any(upd):
            break
        filled_z[upd] = val_sum[upd] / cnt_sum[upd]
        ground_reached[upd] = True

    local_floor_z = np.where(ground_reached, filled_z, np.float32(global_floor_z)).astype(np.float32)
    return local_floor_z, ground_known, ground_reached


def _binary_dilate(mask: np.ndarray, iters: int = 1) -> np.ndarray:
    """8-connected binary dilation using pure numpy."""
    out = np.asarray(mask, dtype=bool).copy()
    for _ in range(max(0, int(iters))):
        p = np.pad(out, 1, mode="constant", constant_values=False)
        out = (
            p[:-2, :-2] | p[:-2, 1:-1] | p[:-2, 2:]
            | p[1:-1, :-2] | p[1:-1, 1:-1] | p[1:-1, 2:]
            | p[2:, :-2] | p[2:, 1:-1] | p[2:, 2:]
        )
    return out


def _binary_erode(mask: np.ndarray, iters: int = 1) -> np.ndarray:
    """8-connected binary erosion using pure numpy."""
    out = np.asarray(mask, dtype=bool).copy()
    for _ in range(max(0, int(iters))):
        p = np.pad(out, 1, mode="constant", constant_values=True)
        out = (
            p[:-2, :-2] & p[:-2, 1:-1] & p[:-2, 2:]
            & p[1:-1, :-2] & p[1:-1, 1:-1] & p[1:-1, 2:]
            & p[2:, :-2] & p[2:, 1:-1] & p[2:, 2:]
        )
    return out


def _connected_components_8(mask: np.ndarray):
    """Return list of (ys, xs) numpy index arrays for 8-connected True components."""
    h, w = mask.shape
    visited = np.zeros((h, w), dtype=bool)
    comps = []
    for sy, sx in zip(*np.where(mask)):
        sy_i, sx_i = int(sy), int(sx)
        if visited[sy_i, sx_i]:
            continue
        q = deque([(sy_i, sx_i)])
        visited[sy_i, sx_i] = True
        ys, xs = [], []
        while q:
            cy, cx = q.popleft()
            ys.append(cy)
            xs.append(cx)
            y0, y1 = max(0, cy - 1), min(h, cy + 2)
            x0, x1 = max(0, cx - 1), min(w, cx + 2)
            for ny in range(y0, y1):
                for nx in range(x0, x1):
                    if mask[ny, nx] and not visited[ny, nx]:
                        visited[ny, nx] = True
                        q.append((ny, nx))
        comps.append((np.asarray(ys, dtype=np.int32), np.asarray(xs, dtype=np.int32)))
    return comps


def _split_non_convex_component(ys: np.ndarray, xs: np.ndarray, h: int, w: int):
    """Attempt to split L-shaped or neck-joined components into simpler sub-components."""
    y0, y1 = int(ys.min()), int(ys.max())
    x0, x1 = int(xs.min()), int(xs.max())
    lh, lw = y1 - y0 + 1, x1 - x0 + 1
    if lh < 4 or lw < 4:
        return []
    sub = np.zeros((lh, lw), dtype=bool)
    sub[ys - y0, xs - x0] = True

    # Method A: erode to break narrow necks, then assign all original cells to nearest core seed.
    for erode_iters in (1, 2):
        core = _binary_erode(sub, erode_iters)
        core_comps = _connected_components_8(core)
        core_comps = [c for c in core_comps if c[0].size >= 4]
        if len(core_comps) >= 2:
            labels = np.full((lh, lw), -1, dtype=np.int32)
            q = deque()
            for cid, (cys, cxs) in enumerate(core_comps):
                labels[cys, cxs] = cid
                for cy_i, cx_i in zip(cys, cxs):
                    q.append((int(cy_i), int(cx_i), cid))
            while q:
                cy_i, cx_i, cid = q.popleft()
                for ny in range(max(0, cy_i - 1), min(lh, cy_i + 2)):
                    for nx in range(max(0, cx_i - 1), min(lw, cx_i + 2)):
                        if sub[ny, nx] and labels[ny, nx] < 0:
                            labels[ny, nx] = cid
                            q.append((ny, nx, cid))
            out = []
            for cid in range(len(core_comps)):
                pys, pxs = np.where(labels == cid)
                if pys.size >= 4:
                    out.append((pys.astype(np.int32) + y0, pxs.astype(np.int32) + x0))
            if len(out) >= 2:
                return [out]

    # Method B: L-shape cut — return candidate decompositions from both the sharpest
    # row-width and col-height step transitions so callers can test each orientation cleanly.
    row_prof = sub.sum(axis=1).astype(np.float64)
    col_prof = sub.sum(axis=0).astype(np.float64)
    candidate_cuts = []
    if lh >= 6 and row_prof.max() > 0:
        r_diff = np.abs(np.diff(row_prof))
        idx = int(np.argmax(r_diff))
        rel = float(r_diff[idx]) / float(row_prof.max())
        if 1 <= idx <= lh - 3 and rel >= 0.35:
            candidate_cuts.append(("row", idx + 1))
    if lw >= 6 and col_prof.max() > 0:
        c_diff = np.abs(np.diff(col_prof))
        idx = int(np.argmax(c_diff))
        rel = float(c_diff[idx]) / float(col_prof.max())
        if 1 <= idx <= lw - 3 and rel >= 0.35:
            candidate_cuts.append(("col", idx + 1))

    decompositions = []
    for kind, cut_idx in candidate_cuts:
        parts = []
        if kind == "row":
            slices = ((sub[:cut_idx, :], 0, 0), (sub[cut_idx:, :], cut_idx, 0))
        else:
            slices = ((sub[:, :cut_idx], 0, 0), (sub[:, cut_idx:], 0, cut_idx))
        for mask_part, off_y, off_x in slices:
            for cys, cxs in _connected_components_8(mask_part):
                if cys.size >= 4:
                    parts.append((cys + y0 + off_y, cxs + x0 + off_x))
        if len(parts) >= 2:
            decompositions.append(parts)
    return decompositions


def auto_generate_tunnel_mask(
    xyz: np.ndarray,
    base_arr: np.ndarray,
    origin_x: float,
    origin_y: float,
    res: float,
    floor_z=None,
    origin_yaw: float = 0.0,
    z_wall_min: float = 0.08,
    z_wall_max: float = 0.19,
    z_beam_max: float = 0.38,
    min_area_m2: float = 0.08,
    max_area_m2: float = 3.50,
    min_bilateral_ratio: float = 0.68,
    min_beam_dense_ratio: float = 0.42,
    min_mean_beam_pts: float = 1.45,
    min_minor_span_m: float = 0.25,
    min_corridor_width_m: float = 0.45,
    max_corridor_width_m: float = 1.35,
    min_portal_free_ratio: float = 0.65,
    min_interior_free_ratio: float = 0.70,
    dilate_cells: int = 0,
):
    """Automatically detect hollow low-beam tunnels from 3D PCD + 2D occupancy map.

    Uses a continuous local ground height surface ``z_floor(y, x)`` (so walled ramps
    are not mistaken for tunnels, while elevated/tilted tunnels remain detectable),
    enforces vertical hollow clearance and bilateral corridor width bounds, and
    splits L-shaped / neck-joined candidate components before PCA scoring.
    """
    h, w = base_arr.shape
    out_mask = np.zeros((h, w), dtype=bool)
    if xyz.size == 0 or res <= 1e-9 or h == 0 or w == 0:
        return out_mask, {
            "floor_z": 0.0 if floor_z is None else float(floor_z),
            "num_tunnels": 0,
            "num_cells": 0,
            "candidates_checked": 0,
            "tunnels": [],
        }

    if floor_z is None:
        floor_z = estimate_pcd_floor_z(
            xyz,
            base_arr=base_arr,
            origin_x=origin_x,
            origin_y=origin_y,
            res=res,
            origin_yaw=origin_yaw,
        )
    else:
        floor_z = float(floor_z)

    ix, iy, in_bounds = _world_to_grid(
        xyz, h, w, origin_x, origin_y, res, origin_yaw=origin_yaw
    )
    if not np.any(in_bounds):
        return out_mask, {
            "floor_z": floor_z,
            "num_tunnels": 0,
            "num_cells": 0,
            "candidates_checked": 0,
            "tunnels": [],
        }

    ix = ix[in_bounds]
    iy = iy[in_bounds]
    xyz_in = xyz[in_bounds]
    local_floor_z, _ground_known, ground_reached = estimate_local_floor_z_grid(
        xyz_in, base_arr, ix, iy, res, floor_z
    )
    z_rel = xyz_in[:, 2] - local_floor_z[iy, ix]

    floor_counts = np.zeros((h, w), dtype=np.int32)
    wall_counts = np.zeros((h, w), dtype=np.int32)
    beam_counts = np.zeros((h, w), dtype=np.int32)
    floor_max_z_rel = np.full((h, w), -np.inf, dtype=np.float32)
    beam_min_z_rel = np.full((h, w), np.inf, dtype=np.float32)

    is_floor = (z_rel >= np.float32(-0.08)) & (z_rel < np.float32(z_wall_min))
    is_wall = (z_rel >= np.float32(z_wall_min)) & (z_rel <= np.float32(z_wall_max))
    is_beam = (z_rel > np.float32(z_wall_max)) & (z_rel <= np.float32(z_beam_max))
    if np.any(is_floor):
        np.add.at(floor_counts, (iy[is_floor], ix[is_floor]), 1)
        np.maximum.at(floor_max_z_rel, (iy[is_floor], ix[is_floor]), z_rel[is_floor])
    if np.any(is_wall):
        np.add.at(wall_counts, (iy[is_wall], ix[is_wall]), 1)
    if np.any(is_beam):
        np.add.at(beam_counts, (iy[is_beam], ix[is_beam]), 1)
        np.minimum.at(beam_min_z_rel, (iy[is_beam], ix[is_beam]), z_rel[is_beam])

    floor_top_rel = np.where(np.isfinite(floor_max_z_rel), floor_max_z_rel, np.float32(0.0))
    hollow_gap_ok = (
        (beam_counts >= 1)
        & (wall_counts < 2)
        & ((beam_min_z_rel - floor_top_rel) >= np.float32(z_wall_max))
    )

    portal_free = (base_arr >= 230) & (wall_counts < 2)
    # Allow Match-1 maps where treat_low_clearance_as_obstacle=true marked hollow tunnels as
    # occupied (0) or unknown (205), as long as no 3D lower-band wall exists and either reached
    # 2D free ground or nearby 3D floor points (<= 1 cell) confirm a passable floor beneath.
    has_floor = floor_counts >= 1
    non_wall_hollow = (wall_counts < 2) & (
        ((base_arr >= 230) & ground_reached)
        | has_floor
        | (_binary_dilate(has_floor, 1) & (beam_counts >= 1))
    )
    wall_mask = (wall_counts >= 2) | ((base_arr < 100) & (beam_counts == 0))

    # Close 1-cell beam dropout gaps strictly within hollow non-wall cells.
    beam_free = non_wall_hollow & hollow_gap_ok
    cand = _binary_erode(_binary_dilate(beam_free, 1), 1) & non_wall_hollow

    comps = _connected_components_8(cand)
    wy_all, wx_all = np.where(wall_mask)
    wall_pts = (
        np.column_stack([wx_all * res, (h - 1 - wy_all) * res])
        if wy_all.size > 0
        else np.empty((0, 2), dtype=np.float64)
    )

    kept_tunnels = []
    candidates_checked = 0

    def _eval_component(ys: np.ndarray, xs: np.ndarray):
        nonlocal candidates_checked
        n = int(ys.size)
        area_m2 = float(n * res * res)
        if area_m2 < min_area_m2 or area_m2 > max_area_m2:
            return None, None
        candidates_checked += 1

        bs2 = float(np.mean(beam_counts[ys, xs] >= 2))
        mb = float(np.mean(beam_counts[ys, xs]))
        if bs2 < min_beam_dense_ratio or mb < min_mean_beam_pts:
            return None, None

        pts = np.column_stack([xs * res, (h - 1 - ys) * res]).astype(np.float64)
        ctr = pts.mean(axis=0)
        d = pts - ctr
        cov = (d.T @ d) / max(1, n)
        _, evecs = np.linalg.eigh(cov)
        u_vec = evecs[:, 1]
        v_vec = evecs[:, 0]
        pu = d @ u_vec
        pv = d @ v_vec
        maj_span = float(pu.max() - pu.min() + res)
        min_span = float(pv.max() - pv.min() + res)
        if min_span < min_minor_span_m:
            return None, (area_m2, maj_span, min_span)

        best_score = -1.0
        best_bilat = 0.0
        best_portal = 0.0
        best_int_free = 0.0
        best_width = 0.0
        if wall_pts.shape[0] > 0:
            wd = wall_pts - ctr
            for axis_vec, perp_vec, p_ax, p_perp in (
                (u_vec, v_vec, pu, pv),
                (v_vec, u_vec, pv, pu),
            ):
                ax_lo, ax_hi = float(p_ax.min()), float(p_ax.max())
                perp_lo, perp_hi = float(p_perp.min()), float(p_perp.max())
                corridor_width_m = (ax_hi - ax_lo) + res
                if (
                    corridor_width_m < min_corridor_width_m
                    or corridor_width_m > max_corridor_width_m
                ):
                    continue

                w_ax = wd @ axis_vec
                w_perp = wd @ perp_vec
                n_s = max(3, int(np.ceil((perp_hi - perp_lo + res) / 0.10)))
                edges_p = np.linspace(perp_lo - 0.5 * res, perp_hi + 0.5 * res, n_s + 1)
                both = 0
                for si in range(n_s):
                    in_s = (w_perp >= edges_p[si]) & (w_perp <= edges_p[si + 1])
                    if not np.any(in_s):
                        continue
                    wa = w_ax[in_s]
                    if (
                        np.any((wa >= ax_hi - 0.05) & (wa <= ax_hi + 0.35))
                        and np.any((wa <= ax_lo + 0.05) & (wa >= ax_lo - 0.35))
                    ):
                        both += 1
                bilat = both / float(n_s)

                s_ax = np.linspace(
                    ax_lo + 0.05, ax_hi - 0.05, max(3, int(round((ax_hi - ax_lo) / res)))
                )
                s_d = np.arange(0.12, 0.52, res)
                side_fracs = []
                for sign in (-1.0, 1.0):
                    p_base = perp_hi if sign > 0 else perp_lo
                    sf = 0
                    st = 0
                    for da in s_ax:
                        for dd in s_d:
                            pt = ctr + da * axis_vec + (p_base + sign * dd) * perp_vec
                            cx_i = int(round(pt[0] / res))
                            cy_i = (h - 1) - int(round(pt[1] / res))
                            st += 1
                            if 0 <= cy_i < h and 0 <= cx_i < w and portal_free[cy_i, cx_i]:
                                sf += 1
                    side_fracs.append(sf / float(max(1, st)))
                portal = min(side_fracs)

                s_perp = np.linspace(perp_lo, perp_hi, max(3, int(round((perp_hi - perp_lo) / res))))
                ifil = 0
                itot = 0
                for da in s_ax:
                    for dp in s_perp:
                        pt = ctr + da * axis_vec + dp * perp_vec
                        cx_i = int(round(pt[0] / res))
                        cy_i = (h - 1) - int(round(pt[1] / res))
                        itot += 1
                        if 0 <= cy_i < h and 0 <= cx_i < w and non_wall_hollow[cy_i, cx_i]:
                            ifil += 1
                int_free = ifil / float(max(1, itot))

                score = bilat * portal * int_free
                if score > best_score:
                    best_score = score
                    best_bilat = bilat
                    best_portal = portal
                    best_int_free = int_free
                    best_width = corridor_width_m

        if (
            best_bilat >= min_bilateral_ratio
            and best_portal >= min_portal_free_ratio
            and best_int_free >= min_interior_free_ratio
        ):
            comp_mask = np.zeros((h, w), dtype=bool)
            comp_mask[ys, xs] = True
            if dilate_cells > 0:
                comp_mask = _binary_dilate(comp_mask, dilate_cells) & non_wall_hollow
            info = {
                "cells": int(np.count_nonzero(comp_mask)),
                "raw_cells": n,
                "area_m2": round(area_m2, 3),
                "bilateral_ratio": round(best_bilat, 3),
                "portal_free_ratio": round(best_portal, 3),
                "interior_free_ratio": round(best_int_free, 3),
                "beam_dense_ratio": round(bs2, 3),
                "mean_beam_pts": round(mb, 3),
                "minor_span_m": round(min_span, 3),
                "major_span_m": round(maj_span, 3),
                "corridor_width_m": round(best_width, 3),
                "bbox_yx": [int(ys.min()), int(ys.max()), int(xs.min()), int(xs.max())],
            }
            return (comp_mask, info), (area_m2, maj_span, min_span)
        return None, (area_m2, maj_span, min_span)

    work = deque((ys, xs, 0) for ys, xs in sorted(comps, key=lambda c: -int(c[0].size)))
    while work:
        ys, xs, depth = work.popleft()
        accepted, geom = _eval_component(ys, xs)
        if accepted is not None:
            comp_mask, info = accepted
            out_mask |= comp_mask
            kept_tunnels.append(info)
            continue
        if depth >= 2:
            continue
        area_m2 = float(ys.size * res * res)
        need_split = area_m2 > max_area_m2
        if not need_split and geom is not None:
            _, maj_span, min_span = geom
            fill_ratio = area_m2 / max(1e-6, maj_span * min_span)
            need_split = fill_ratio < 0.78
        if need_split:
            for decomp in _split_non_convex_component(ys, xs, h, w):
                found_in_decomp = False
                for pys, pxs in decomp:
                    sub_acc, _ = _eval_component(pys, pxs)
                    if sub_acc is not None:
                        comp_mask, info = sub_acc
                        out_mask |= comp_mask
                        kept_tunnels.append(info)
                        found_in_decomp = True
                if found_in_decomp:
                    break
            else:
                decomps = _split_non_convex_component(ys, xs, h, w)
                if decomps:
                    for pys, pxs in decomps[0]:
                        work.append((pys, pxs, depth + 1))

    stats = {
        "floor_z": floor_z,
        "num_tunnels": len(kept_tunnels),
        "num_cells": int(np.count_nonzero(out_mask)),
        "candidates_checked": candidates_checked,
        "tunnels": kept_tunnels,
    }
    return out_mask, stats


def build_pcd_projection_layers(
    xyz: np.ndarray,
    h: int,
    w: int,
    origin_x: float,
    origin_y: float,
    res: float,
    z_floor: float,
    z_wall_min: float = 0.08,
    z_wall_max: float = 0.19,
    z_beam_max: float = 0.38,
    min_pts: int = 2,
    base_arr=None,
    origin_yaw: float = 0.0,
):
    """Project 3D XYZ points into (wall_mask, beam_mask) boolean (H, W) overlays."""
    wall_mask = np.zeros((h, w), dtype=bool)
    beam_mask = np.zeros((h, w), dtype=bool)
    if xyz.size == 0 or res <= 1e-9:
        return wall_mask, beam_mask

    ix, iy, in_bounds = _world_to_grid(
        xyz, h, w, origin_x, origin_y, res, origin_yaw=origin_yaw
    )
    if not np.any(in_bounds):
        return wall_mask, beam_mask

    ix = ix[in_bounds]
    iy = iy[in_bounds]
    xyz_in = xyz[in_bounds]
    if base_arr is not None and base_arr.shape == (h, w):
        local_floor_z, _, _ = estimate_local_floor_z_grid(
            xyz_in, base_arr, ix, iy, res, float(z_floor)
        )
        z_rel = xyz_in[:, 2] - local_floor_z[iy, ix]
    else:
        z_rel = xyz_in[:, 2] - np.float32(z_floor)

    is_wall = (z_rel >= np.float32(z_wall_min)) & (z_rel <= np.float32(z_wall_max))
    if np.any(is_wall):
        wall_counts = np.zeros((h, w), dtype=np.int32)
        np.add.at(wall_counts, (iy[is_wall], ix[is_wall]), 1)
        wall_mask = wall_counts >= min_pts

    is_beam = (z_rel > np.float32(z_wall_max)) & (z_rel <= np.float32(z_beam_max))
    if np.any(is_beam):
        beam_counts = np.zeros((h, w), dtype=np.int32)
        np.add.at(beam_counts, (iy[is_beam], ix[is_beam]), 1)
        beam_mask = (beam_counts >= min_pts) & (~wall_mask)

    return wall_mask, beam_mask


def parse_pose6_str(pose_str: str):
    if not pose_str:
        return None
    parts = [p.strip() for p in pose_str.replace(";", ",").split(",") if p.strip()]
    if len(parts) != 6:
        raise ValueError(f"--pcd-pose expects 6 comma-separated floats (x,y,z,r,p,y), got: {pose_str}")
    return [float(v) for v in parts]


def load_existing_mask(mask_yaml_path: Path, expected_shape) -> np.ndarray:
    """Load an existing boolean tunnel mask (H, W) aligned with the base map."""
    h, w = expected_shape
    if not mask_yaml_path.exists():
        return np.zeros((h, w), dtype=bool)
    meta, _, arr = load_map_yaml(mask_yaml_path)
    if arr.shape != (h, w):
        raise ValueError(
            f"Existing tunnel mask shape {arr.shape} != base map shape {(h, w)}: {mask_yaml_path}"
        )
    negate = int(meta.get("negate", 0))
    occ_thresh = float(meta.get("occupied_thresh", 0.65))
    if negate:
        occ = arr.astype(np.float32) / 255.0
    else:
        occ = (255.0 - arr.astype(np.float32)) / 255.0
    return occ >= occ_thresh


def save_tunnel_mask(
    base_yaml_path: Path,
    base_meta: dict,
    base_img_path: Path,
    base_arr: np.ndarray,
    mask: np.ndarray,
    mask_yaml_path: Path,
    clear_base_map_obstacles: bool = False,
    write_base_map: bool = False,
):
    """Save binary P5 PGM + ROS map YAML for painted tunnel cells.

    Only overwrites ``base_img_path`` (after creating a timestamped backup) when
    ``write_base_map`` is True or ``clear_base_map_obstacles`` modifies pixels
    inside the painted tunnel mask. Leaving both False guarantees ``map_id``
    (SHA-256 of the base OccupancyGrid) remains untouched.
    """
    mask_yaml_path = Path(mask_yaml_path).resolve()
    mask_pgm_path = mask_yaml_path.with_suffix(".pgm")

    # Standard ROS trinary map convention: 0 = occupied (tunnel cell), 254 = free (non-tunnel)
    pgm_arr = np.where(mask, np.uint8(0), np.uint8(254))
    Image.fromarray(pgm_arr, mode="L").save(mask_pgm_path)

    orig = [float(v) for v in base_meta.get("origin", [0.0, 0.0, 0.0])]
    while len(orig) < 3:
        orig.append(0.0)
    with open(mask_yaml_path, "w", encoding="utf-8") as f:
        f.write(f"image: {mask_pgm_path.name}\n")
        f.write("mode: trinary\n")
        f.write(f"resolution: {float(base_meta['resolution'])}\n")
        f.write(f"origin: [{orig[0]}, {orig[1]}, {orig[2]}]\n")
        f.write("negate: 0\n")
        f.write("occupied_thresh: 0.65\n")
        f.write("free_thresh: 0.196\n")

    backup_path = None
    changed_pixels = 0
    updated = base_arr.copy()
    if clear_base_map_obstacles and np.any(mask):
        # Only turn occupied/unknown pixels inside painted tunnel cells to free white (254)
        to_clear = mask & (updated < 230)
        updated[to_clear] = np.uint8(254)

    if write_base_map or (clear_base_map_obstacles and np.any(mask)):
        on_disk = np.array(Image.open(base_img_path).convert("L"), dtype=np.uint8)
        if on_disk.shape != updated.shape or not np.array_equal(on_disk, updated):
            changed_pixels = (
                int(np.count_nonzero(on_disk != updated))
                if on_disk.shape == updated.shape
                else int(updated.size)
            )
            ts = time.strftime("%Y%m%d_%H%M%S")
            backup_path = base_img_path.with_name(f"{base_img_path.name}.bak_{ts}")
            shutil.copy2(base_img_path, backup_path)
            Image.fromarray(updated, mode="L").save(base_img_path)

    return mask_yaml_path, mask_pgm_path, backup_path, changed_pixels


class TunnelMaskPainterApp:
    """Lightweight tkinter + PIL grid painter for ROS 2 occupancy maps."""

    def __init__(self, root, map_yaml_path: Path, mask_yaml_path: Path, pcd_path=None, pcd_pose=None):
        import tkinter as tk
        from tkinter import filedialog, messagebox, ttk

        self.tk = tk
        self.ttk = ttk
        self.filedialog = filedialog
        self.messagebox = messagebox
        from PIL import ImageTk

        self.ImageTk = ImageTk
        self.root = root
        self.map_yaml_path = Path(map_yaml_path).resolve()
        self.mask_yaml_path = Path(mask_yaml_path).resolve()

        self.base_meta, self.base_img_path, self.base_arr = load_map_yaml(self.map_yaml_path)
        self.orig_base_arr = self.base_arr.copy()
        self.h, self.w = self.base_arr.shape
        self.res = float(self.base_meta["resolution"])
        orig = self.base_meta.get("origin", [0.0, 0.0, 0.0])
        self.origin_x = float(orig[0])
        self.origin_y = float(orig[1])
        self.origin_yaw = float(orig[2]) if len(orig) >= 3 else 0.0

        try:
            self.mask = load_existing_mask(self.mask_yaml_path, (self.h, self.w))
        except Exception as exc:
            self.messagebox.showwarning("掩码尺寸不匹配", f"{exc}\n将从空白掩码开始。")
            self.mask = np.zeros((self.h, self.w), dtype=bool)

        self.undo_stack = []
        self.zoom = max(1.0, min(8.0, 760.0 / max(self.w, self.h)))
        self.offset_x = 20.0
        self.offset_y = 20.0
        self.edit_mode = tk.StringVar(value="tunnel")  # tunnel | base_erase | base_wall
        self.brush_radius = tk.IntVar(value=1)  # 1 -> 3x3 cells, 0 -> 1x1 cell
        self.rect_mode = tk.BooleanVar(value=False)
        self.show_grid = tk.BooleanVar(value=True)
        self.clear_obstacles_var = tk.BooleanVar(value=False)

        # Display-only 3D PCD projection layer (never touches base_arr, mask, or map_id)
        self.pcd_pose = list(pcd_pose) if pcd_pose is not None else default_pcd_pose(self.map_yaml_path)
        self.pcd_path = Path(pcd_path).resolve() if pcd_path else default_pcd_path(self.map_yaml_path)
        self.pcd_xyz = np.empty((0, 3), dtype=np.float32)
        self.pcd_floor_z = 0.0
        self.pcd_wall_mask = np.zeros((self.h, self.w), dtype=bool)
        self.pcd_beam_mask = np.zeros((self.h, self.w), dtype=bool)
        self.pcd_load_msg = "未加载PCD"
        self.show_pcd = tk.BooleanVar(value=False)
        self.z_wall_min = tk.DoubleVar(value=0.08)
        self.z_wall_max = tk.DoubleVar(value=0.19)
        self.z_beam_max = tk.DoubleVar(value=0.38)

        self._pan_start = None
        self._rect_start = None
        self._rect_preview_id = None
        self._tk_img = None
        self._stroke_snapshot_saved = False

        if self.pcd_path is not None and self.pcd_path.is_file():
            self._load_pcd_file(self.pcd_path, notify_error=False)

        self.root.title(f"离线地图修图与隧道栅格标注工具 - {self.map_yaml_path.name}")
        self.root.geometry("1240x840")
        self._build_ui()
        self._bind_events()
        self._render()

    def _load_pcd_file(self, pcd_path: Path, notify_error: bool = True):
        try:
            xyz = load_pcd_xyz(pcd_path, pose6=self.pcd_pose)
            self.pcd_path = Path(pcd_path).resolve()
            self.pcd_xyz = xyz
            self.pcd_floor_z = estimate_pcd_floor_z(
                xyz,
                base_arr=self.base_arr,
                origin_x=self.origin_x,
                origin_y=self.origin_y,
                res=self.res,
                origin_yaw=self.origin_yaw,
            )
            self._recompute_pcd_layers(render=False)
            self.show_pcd.set(True)
            self.pcd_load_msg = f"PCD: {self.pcd_path.name} ({xyz.shape[0]}点, 地面z={self.pcd_floor_z:+.2f}m)"
        except Exception as exc:
            self.pcd_xyz = np.empty((0, 3), dtype=np.float32)
            self.pcd_wall_mask[:] = False
            self.pcd_beam_mask[:] = False
            self.show_pcd.set(False)
            self.pcd_load_msg = f"PCD加载失败: {exc}"
            if notify_error:
                self.messagebox.showerror("PCD加载失败", str(exc), parent=self.root)

    def _recompute_pcd_layers(self, render: bool = True):
        if self.pcd_xyz.size == 0:
            self.pcd_wall_mask[:] = False
            self.pcd_beam_mask[:] = False
        else:
            try:
                z_wmin = float(self.z_wall_min.get())
                z_wmax = float(self.z_wall_max.get())
                z_bmax = float(self.z_beam_max.get())
            except Exception:
                return
            if z_wmax < z_wmin:
                z_wmax = z_wmin
            if z_bmax < z_wmax:
                z_bmax = z_wmax
            self.pcd_wall_mask, self.pcd_beam_mask = build_pcd_projection_layers(
                self.pcd_xyz,
                self.h,
                self.w,
                self.origin_x,
                self.origin_y,
                self.res,
                self.pcd_floor_z,
                z_wall_min=z_wmin,
                z_wall_max=z_wmax,
                z_beam_max=z_bmax,
                base_arr=self.base_arr,
                origin_yaw=self.origin_yaw,
            )
        if render:
            self._render()

    def _choose_pcd(self):
        init_dir = str(self.pcd_path.parent) if self.pcd_path and self.pcd_path.parent.is_dir() else str(self.map_yaml_path.parent)
        chosen = self.filedialog.askopenfilename(
            title="选择参考 3D PCD 点云文件",
            initialdir=init_dir,
            filetypes=[("PCD point cloud", "*.pcd"), ("All files", "*.*")],
            parent=self.root,
        )
        if chosen:
            self._load_pcd_file(Path(chosen), notify_error=True)
            if hasattr(self, "pcd_info_var"):
                self.pcd_info_var.set(self.pcd_load_msg)
            self._render()

    def _toggle_pcd(self):
        if self.pcd_xyz.size == 0 and not self.show_pcd.get():
            return
        self.show_pcd.set(not self.show_pcd.get())
        self._render()

    def _build_ui(self):
        tk, ttk = self.tk, self.ttk

        bar = ttk.Frame(self.root, padding=(6, 6, 6, 2))
        bar.pack(side=tk.TOP, fill=tk.X)

        mode_frame = ttk.LabelFrame(bar, text="编辑模式 [1/2/3]", padding=(6, 2))
        mode_frame.pack(side=tk.LEFT, padx=(0, 8))
        ttk.Radiobutton(
            mode_frame, text="1:隧道掩码", value="tunnel", variable=self.edit_mode,
            command=self._update_mode_hint
        ).pack(side=tk.LEFT, padx=3)
        ttk.Radiobutton(
            mode_frame, text="2:擦除底图(白)", value="base_erase", variable=self.edit_mode,
            command=self._update_mode_hint
        ).pack(side=tk.LEFT, padx=3)
        ttk.Radiobutton(
            mode_frame, text="3:补画墙体(黑)", value="base_wall", variable=self.edit_mode,
            command=self._update_mode_hint
        ).pack(side=tk.LEFT, padx=3)

        ttk.Label(bar, text="画笔半径(格):").pack(side=tk.LEFT)
        brush_spin = ttk.Spinbox(
            bar, from_=0, to=12, width=4, textvariable=self.brush_radius
        )
        brush_spin.pack(side=tk.LEFT, padx=(2, 8))

        ttk.Checkbutton(
            bar, text="矩形框选 [R]", variable=self.rect_mode
        ).pack(side=tk.LEFT, padx=4)
        ttk.Checkbutton(
            bar, text="显示网格 [G]", variable=self.show_grid, command=self._render
        ).pack(side=tk.LEFT, padx=4)
        ttk.Checkbutton(
            bar,
            text="保存时擦通隧道区黑格(会改map_id)",
            variable=self.clear_obstacles_var,
            command=lambda: self._update_status(-1, -1),
        ).pack(side=tk.LEFT, padx=8)

        ttk.Button(bar, text="撤销 [Ctrl+Z]", command=self.undo).pack(side=tk.RIGHT, padx=3)
        ttk.Button(bar, text="清空掩码", command=self.clear_all).pack(side=tk.RIGHT, padx=3)
        ttk.Button(bar, text="还原底图", command=self.reset_base_map).pack(side=tk.RIGHT, padx=3)
        ttk.Button(bar, text="重置视角 [0]", command=self.reset_view).pack(side=tk.RIGHT, padx=3)
        ttk.Button(bar, text="保存 [Ctrl+S]", command=self.save).pack(side=tk.RIGHT, padx=3)

        pcd_bar = ttk.Frame(self.root, padding=(8, 2, 8, 2))
        pcd_bar.pack(side=tk.TOP, fill=tk.X)
        ttk.Checkbutton(
            pcd_bar, text="显示3D点云投影 [P]", variable=self.show_pcd, command=self._render
        ).pack(side=tk.LEFT, padx=(0, 8))
        ttk.Label(pcd_bar, text="墙体下限(m):").pack(side=tk.LEFT)
        z_wmin_sb = ttk.Spinbox(
            pcd_bar, from_=-0.20, to=1.00, increment=0.02, width=5,
            textvariable=self.z_wall_min, command=lambda: self._recompute_pcd_layers(True)
        )
        z_wmin_sb.pack(side=tk.LEFT, padx=(2, 6))
        ttk.Label(pcd_bar, text="矮梁下限(m):").pack(side=tk.LEFT)
        z_wmax_sb = ttk.Spinbox(
            pcd_bar, from_=0.05, to=1.50, increment=0.02, width=5,
            textvariable=self.z_wall_max, command=lambda: self._recompute_pcd_layers(True)
        )
        z_wmax_sb.pack(side=tk.LEFT, padx=(2, 6))
        ttk.Label(pcd_bar, text="矮梁上限(m):").pack(side=tk.LEFT)
        z_bmax_sb = ttk.Spinbox(
            pcd_bar, from_=0.10, to=2.00, increment=0.02, width=5,
            textvariable=self.z_beam_max, command=lambda: self._recompute_pcd_layers(True)
        )
        z_bmax_sb.pack(side=tk.LEFT, padx=(2, 10))
        for sb in (z_wmin_sb, z_wmax_sb, z_bmax_sb):
            sb.bind("<Return>", lambda _e: self._recompute_pcd_layers(True))
            sb.bind("<FocusOut>", lambda _e: self._recompute_pcd_layers(True))

        ttk.Label(
            pcd_bar, text="蓝=侧墙/柱  青=悬空矮梁(洞口顶)  橙=已涂隧道", foreground="#1b5e7a"
        ).pack(side=tk.LEFT, padx=(0, 10))
        ttk.Button(pcd_bar, text="自动预生成掩码 [A]", command=self.auto_generate_mask).pack(side=tk.RIGHT, padx=3)
        ttk.Button(pcd_bar, text="加载PCD...", command=self._choose_pcd).pack(side=tk.RIGHT, padx=3)
        self.pcd_info_var = tk.StringVar(value=self.pcd_load_msg)
        ttk.Label(pcd_bar, textvariable=self.pcd_info_var, foreground="#555555").pack(side=tk.RIGHT, padx=6)

        self.help_var = tk.StringVar(value="")
        help_lbl = ttk.Label(self.root, textvariable=self.help_var, padding=(8, 2))
        help_lbl.pack(side=tk.TOP, fill=tk.X)
        self._update_mode_hint()

        self.canvas = tk.Canvas(self.root, bg="#22252a", highlightthickness=0)
        self.canvas.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        self.status_var = tk.StringVar(value="")
        status_bar = ttk.Label(self.root, textvariable=self.status_var, padding=(8, 4))
        status_bar.pack(side=tk.BOTTOM, fill=tk.X)

    def _update_mode_hint(self):
        mode = self.edit_mode.get()
        if mode == "tunnel":
            action = "当前[1:隧道掩码] 左键=涂隧道格 | 右键=擦隧道格（不改底图、不影响map_id）"
        elif mode == "base_erase":
            action = "当前[2:擦除底图] 左键=擦白通行(254) | 右键=还原原像素（保存将改底图与map_id）"
        else:
            action = "当前[3:补画墙体] 左键=画黑墙(0) | 右键=擦白通行(254)（保存将改底图与map_id）"
        self.help_var.set(
            f"{action}  ||  滚轮/+/-=缩放 | 中键/Shift+左键=平移 | [/]=画笔大小 | R=矩形 | Ctrl+Z=撤销"
        )
        if hasattr(self, "status_var"):
            self._update_status(-1, -1)

    def _bind_events(self):
        c = self.canvas
        c.bind("<Configure>", lambda _e: self._render())
        c.bind("<ButtonPress-1>", self._on_left_press)
        c.bind("<B1-Motion>", self._on_left_drag)
        c.bind("<ButtonRelease-1>", self._on_left_release)
        c.bind("<ButtonPress-3>", self._on_right_press)
        c.bind("<B3-Motion>", self._on_right_drag)
        c.bind("<ButtonRelease-3>", self._on_right_release)
        c.bind("<ButtonPress-2>", self._on_pan_start)
        c.bind("<B2-Motion>", self._on_pan_drag)
        c.bind("<ButtonRelease-2>", self._on_pan_end)
        c.bind("<Shift-ButtonPress-1>", self._on_pan_start)
        c.bind("<Shift-B1-Motion>", self._on_pan_drag)
        c.bind("<Shift-ButtonRelease-1>", self._on_pan_end)
        c.bind("<Motion>", self._on_mouse_move)
        # Linux & Windows wheel events
        c.bind("<Button-4>", lambda e: self._zoom_at(e.x, e.y, 1.25))
        c.bind("<Button-5>", lambda e: self._zoom_at(e.x, e.y, 0.8))
        c.bind("<MouseWheel>", lambda e: self._zoom_at(e.x, e.y, 1.25 if e.delta > 0 else 0.8))

        def _bind_hotkey(seq, fn):
            def _handler(_e):
                focused = self.root.focus_get()
                if isinstance(focused, (tk.Entry, tk.Spinbox, ttk.Entry, ttk.Spinbox)):
                    return None
                fn()
                return "break"
            self.root.bind(seq, _handler)

        self.root.bind("<Control-s>", lambda _e: self.save())
        self.root.bind("<Control-z>", lambda _e: self.undo())
        _bind_hotkey("1", lambda: (self.edit_mode.set("tunnel"), self._update_mode_hint()))
        _bind_hotkey("2", lambda: (self.edit_mode.set("base_erase"), self._update_mode_hint()))
        _bind_hotkey("3", lambda: (self.edit_mode.set("base_wall"), self._update_mode_hint()))
        _bind_hotkey("r", lambda: self.rect_mode.set(not self.rect_mode.get()))
        _bind_hotkey("g", lambda: (self.show_grid.set(not self.show_grid.get()), self._render()))
        _bind_hotkey("p", self._toggle_pcd)
        _bind_hotkey("P", self._toggle_pcd)
        _bind_hotkey("a", self.auto_generate_mask)
        _bind_hotkey("A", self.auto_generate_mask)
        _bind_hotkey("0", self.reset_view)
        _bind_hotkey("+", lambda: self._zoom_center(1.25))
        _bind_hotkey("=", lambda: self._zoom_center(1.25))
        _bind_hotkey("-", lambda: self._zoom_center(0.8))
        _bind_hotkey("[", lambda: self.brush_radius.set(max(0, self.brush_radius.get() - 1)))
        _bind_hotkey("]", lambda: self.brush_radius.set(min(12, self.brush_radius.get() + 1)))

    def _canvas_to_img(self, cx: float, cy: float):
        ix = int(np.floor((cx - self.offset_x) / self.zoom))
        iy = int(np.floor((cy - self.offset_y) / self.zoom))
        return ix, iy

    def _push_undo(self):
        self.undo_stack.append((self.mask.copy(), self.base_arr.copy()))
        if len(self.undo_stack) > 30:
            self.undo_stack.pop(0)

    def _apply_region(self, x0: int, x1: int, y0: int, y1: int, primary: bool):
        x0, x1 = max(0, x0), min(self.w - 1, x1)
        y0, y1 = max(0, y0), min(self.h - 1, y1)
        if x0 > x1 or y0 > y1:
            return
        mode = self.edit_mode.get()
        if mode == "tunnel":
            self.mask[y0 : y1 + 1, x0 : x1 + 1] = primary
        elif mode == "base_erase":
            if primary:
                self.base_arr[y0 : y1 + 1, x0 : x1 + 1] = np.uint8(254)
            else:
                self.base_arr[y0 : y1 + 1, x0 : x1 + 1] = self.orig_base_arr[
                    y0 : y1 + 1, x0 : x1 + 1
                ]
        else:  # base_wall
            val = np.uint8(0) if primary else np.uint8(254)
            self.base_arr[y0 : y1 + 1, x0 : x1 + 1] = val

    def _paint_disc(self, ix: int, iy: int, primary: bool):
        r = max(0, int(self.brush_radius.get()))
        self._apply_region(ix - r, ix + r, iy - r, iy + r, primary)

    def _paint_rect(self, p0, p1, primary: bool):
        x0, x1 = sorted((p0[0], p1[0]))
        y0, y1 = sorted((p0[1], p1[1]))
        self._apply_region(x0, x1, y0, y1, primary)

    def _rect_color(self, primary: bool) -> str:
        mode = self.edit_mode.get()
        if mode == "tunnel":
            return "#ff5722" if primary else "#00bcd4"
        if mode == "base_erase":
            return "#4caf50" if primary else "#9e9e9e"
        return "#e91e63" if primary else "#4caf50"

    def _on_left_press(self, event):
        if event.state & 0x0001:  # Shift held -> pan
            return
        ix, iy = self._canvas_to_img(event.x, event.y)
        self._push_undo()
        self._stroke_snapshot_saved = True
        if self.rect_mode.get():
            self._rect_start = (ix, iy)
        else:
            self._paint_disc(ix, iy, True)
            self._render()

    def _on_left_drag(self, event):
        if event.state & 0x0001:
            return
        ix, iy = self._canvas_to_img(event.x, event.y)
        self._update_status(ix, iy)
        if self.rect_mode.get() and self._rect_start is not None:
            self._draw_rect_preview(self._rect_start, (ix, iy), self._rect_color(True))
        else:
            self._paint_disc(ix, iy, True)
            self._render()

    def _on_left_release(self, event):
        if self.rect_mode.get() and self._rect_start is not None:
            ix, iy = self._canvas_to_img(event.x, event.y)
            self._paint_rect(self._rect_start, (ix, iy), True)
            self._rect_start = None
            self._clear_rect_preview()
            self._render()
        self._stroke_snapshot_saved = False

    def _on_right_press(self, event):
        ix, iy = self._canvas_to_img(event.x, event.y)
        self._push_undo()
        self._stroke_snapshot_saved = True
        if self.rect_mode.get():
            self._rect_start = (ix, iy)
        else:
            self._paint_disc(ix, iy, False)
            self._render()

    def _on_right_drag(self, event):
        ix, iy = self._canvas_to_img(event.x, event.y)
        self._update_status(ix, iy)
        if self.rect_mode.get() and self._rect_start is not None:
            self._draw_rect_preview(self._rect_start, (ix, iy), self._rect_color(False))
        else:
            self._paint_disc(ix, iy, False)
            self._render()

    def _on_right_release(self, event):
        if self.rect_mode.get() and self._rect_start is not None:
            ix, iy = self._canvas_to_img(event.x, event.y)
            self._paint_rect(self._rect_start, (ix, iy), False)
            self._rect_start = None
            self._clear_rect_preview()
            self._render()
        self._stroke_snapshot_saved = False

    def _draw_rect_preview(self, p0, p1, color: str):
        self._clear_rect_preview()
        x0, x1 = sorted((p0[0], p1[0]))
        y0, y1 = sorted((p0[1], p1[1]))
        cx0 = self.offset_x + x0 * self.zoom
        cy0 = self.offset_y + y0 * self.zoom
        cx1 = self.offset_x + (x1 + 1) * self.zoom
        cy1 = self.offset_y + (y1 + 1) * self.zoom
        self._rect_preview_id = self.canvas.create_rectangle(
            cx0, cy0, cx1, cy1, outline=color, width=2, dash=(4, 2)
        )

    def _clear_rect_preview(self):
        if self._rect_preview_id is not None:
            self.canvas.delete(self._rect_preview_id)
            self._rect_preview_id = None

    def _on_pan_start(self, event):
        self._pan_start = (event.x, event.y, self.offset_x, self.offset_y)

    def _on_pan_drag(self, event):
        if self._pan_start is None:
            return
        sx, sy, ox, oy = self._pan_start
        self.offset_x = ox + (event.x - sx)
        self.offset_y = oy + (event.y - sy)
        self._render()

    def _on_pan_end(self, _event):
        self._pan_start = None

    def _zoom_at(self, cx: float, cy: float, factor: float):
        new_zoom = max(0.5, min(28.0, self.zoom * factor))
        if abs(new_zoom - self.zoom) < 1e-6:
            return
        wx = (cx - self.offset_x) / self.zoom
        wy = (cy - self.offset_y) / self.zoom
        self.zoom = new_zoom
        self.offset_x = cx - wx * self.zoom
        self.offset_y = cy - wy * self.zoom
        self._render()

    def _zoom_center(self, factor: float):
        cw = max(1, self.canvas.winfo_width())
        ch = max(1, self.canvas.winfo_height())
        self._zoom_at(0.5 * cw, 0.5 * ch, factor)

    def reset_view(self):
        cw = max(200, self.canvas.winfo_width())
        ch = max(200, self.canvas.winfo_height())
        self.zoom = max(0.5, min(16.0, min((cw - 40) / self.w, (ch - 40) / self.h)))
        self.offset_x = 0.5 * (cw - self.w * self.zoom)
        self.offset_y = 0.5 * (ch - self.h * self.zoom)
        self._render()

    def undo(self):
        if self.undo_stack:
            self.mask, self.base_arr = self.undo_stack.pop()
            self._render()

    def auto_generate_mask(self):
        if self.pcd_xyz.size == 0:
            self.messagebox.showwarning("未加载PCD", "请先加载参考 3D PCD 点云后再自动预生成隧道掩码。", parent=self.root)
            return
        try:
            z_wmin = float(self.z_wall_min.get())
            z_wmax = float(self.z_wall_max.get())
            z_bmax = float(self.z_beam_max.get())
        except Exception as exc:
            self.messagebox.showerror("参数错误", f"高度参数无效: {exc}", parent=self.root)
            return
        if z_wmax < z_wmin:
            z_wmax = z_wmin
        if z_bmax < z_wmax:
            z_bmax = z_wmax

        mode = "replace"
        if np.any(self.mask):
            choice = self.messagebox.askyesnocancel(
                "已有隧道掩码",
                "当前已有已涂隧道格：\n"
                "• 是(Yes)：覆盖替换现有掩码\n"
                "• 否(No)：与现有掩码合并（保留手涂）\n"
                "• 取消(Cancel)：放弃本次生成",
                parent=self.root,
            )
            if choice is None:
                return
            mode = "replace" if choice else "merge"

        auto_mask, stats = auto_generate_tunnel_mask(
            self.pcd_xyz,
            self.base_arr,
            self.origin_x,
            self.origin_y,
            self.res,
            floor_z=self.pcd_floor_z,
            origin_yaw=self.origin_yaw,
            z_wall_min=z_wmin,
            z_wall_max=z_wmax,
            z_beam_max=z_bmax,
        )
        self._push_undo()
        if mode == "merge":
            self.mask = self.mask | auto_mask
        else:
            self.mask = auto_mask
        self._render()
        self.messagebox.showinfo(
            "自动预生成完成",
            f"检测到 {stats['num_tunnels']} 个隧道候选区域，新增/生成 {stats['num_cells']} 个格子\n"
            f"（地面 z={stats['floor_z']:+.2f}m，共检查 {stats['candidates_checked']} 个候选）。\n\n"
            "请检查橙色区域是否正确，可用画笔微调后按 Ctrl+S 保存。",
            parent=self.root,
        )

    def clear_all(self):
        if np.any(self.mask):
            self._push_undo()
            self.mask[:] = False
            self._render()

    def reset_base_map(self):
        if not np.array_equal(self.base_arr, self.orig_base_arr):
            self._push_undo()
            self.base_arr = self.orig_base_arr.copy()
            self._render()

    def _base_will_change(self) -> bool:
        if not np.array_equal(self.base_arr, self.orig_base_arr):
            return True
        if self.clear_obstacles_var.get() and np.any(self.mask & (self.base_arr < 230)):
            return True
        return False

    def save(self):
        try:
            will_modify_base = self._base_will_change()
            if will_modify_base:
                confirmed = self.messagebox.askyesno(
                    "修改底图会影响 map_id — 确认保存？",
                    (
                        f"本次保存将修改底图文件：{self.base_img_path.name}（会自动生成 .bak 备份）。\n\n"
                        "注意：auto_nav / online_slam_goal_gui 的 map 帧标点会对 /map 全部像素做 SHA-256 校验（map_id）。\n"
                        "• 若您尚未离线标点：这是推荐顺序（先修图定稿 → 再用 annotate_map.sh 标点）。\n"
                        "• 若您之前已对本图录过 map 帧点位/路线：修改底图后旧点位会因 map_id 变化而被拒载，需重新标点。\n\n"
                        "确认写入底图并保存隧道掩码吗？"
                    ),
                    parent=self.root,
                )
                if not confirmed:
                    return
            base_dirty = not np.array_equal(self.base_arr, self.orig_base_arr)
            yaml_out, pgm_out, bak_path, changed = save_tunnel_mask(
                self.map_yaml_path,
                self.base_meta,
                self.base_img_path,
                self.base_arr,
                self.mask,
                self.mask_yaml_path,
                clear_base_map_obstacles=self.clear_obstacles_var.get(),
                write_base_map=base_dirty,
            )
            if bak_path is not None:
                # Reload updated base map preview & reset baseline
                _, _, self.base_arr = load_map_yaml(self.map_yaml_path)
                self.orig_base_arr = self.base_arr.copy()
                self._render()
            painted = int(np.count_nonzero(self.mask))
            msg = (
                f"已保存隧道掩码（共 {painted} 个格子）：\n"
                f"  YAML: {yaml_out}\n"
                f"  PGM : {pgm_out}"
            )
            if bak_path is not None:
                msg += (
                    f"\n\n已更新底图 {changed} 个像素（map_id 已更新；若需离线标点请在此之后进行）\n"
                    f"原图备份: {bak_path}"
                )
            else:
                msg += "\n\n底图未改动（原有 map_id 与离线标点完全不受影响）。"
            self.messagebox.showinfo("保存成功", msg)
        except Exception as exc:
            self.messagebox.showerror("保存失败", str(exc))

    def _on_mouse_move(self, event):
        ix, iy = self._canvas_to_img(event.x, event.y)
        self._update_status(ix, iy)

    def _update_status(self, ix: int, iy: int):
        painted = int(np.count_nonzero(self.mask))
        base_tag = "底图将改动(会变map_id)" if self._base_will_change() else "底图未改(map_id不变)"
        if 0 <= ix < self.w and 0 <= iy < self.h:
            gy = self.h - 1 - iy
            mx = self.origin_x + (ix + 0.5) * self.res
            my = self.origin_y + (gy + 0.5) * self.res
            in_mask = " [隧道]" if self.mask[iy, ix] else ""
            self.status_var.set(
                f"地图: {self.w}x{self.h} (res={self.res:.3f}m) | "
                f"格子: ({ix}, {gy}) | map坐标: ({mx:+.2f}, {my:+.2f})m{in_mask} | "
                f"隧道格: {painted} | {base_tag} | 缩放: {self.zoom:.1f}x"
            )
        else:
            self.status_var.set(
                f"地图: {self.w}x{self.h} (res={self.res:.3f}m) | "
                f"隧道格: {painted} | {base_tag} | 缩放: {self.zoom:.1f}x"
            )

    def _compose_rgb(self) -> np.ndarray:
        rgb = np.stack([self.base_arr, self.base_arr, self.base_arr], axis=-1).astype(np.float32)
        if self.show_pcd.get():
            if np.any(self.pcd_wall_mask):
                blue = np.array([40.0, 110.0, 255.0], dtype=np.float32)
                rgb[self.pcd_wall_mask] = 0.48 * rgb[self.pcd_wall_mask] + 0.52 * blue
            if np.any(self.pcd_beam_mask):
                cyan = np.array([0.0, 220.0, 210.0], dtype=np.float32)
                rgb[self.pcd_beam_mask] = 0.38 * rgb[self.pcd_beam_mask] + 0.62 * cyan
        if np.any(self.mask):
            # Bright orange-red translucent tint over painted tunnel cells
            tint = np.array([255.0, 92.0, 32.0], dtype=np.float32)
            rgb[self.mask] = 0.42 * rgb[self.mask] + 0.58 * tint
        return np.clip(rgb, 0, 255).astype(np.uint8)

    def _render(self):
        cw = max(1, self.canvas.winfo_width())
        ch = max(1, self.canvas.winfo_height())
        # Crop only visible image region for smooth 60 FPS zooming even on large maps
        x0 = max(0, int(np.floor(-self.offset_x / self.zoom)))
        y0 = max(0, int(np.floor(-self.offset_y / self.zoom)))
        x1 = min(self.w, int(np.ceil((cw - self.offset_x) / self.zoom)))
        y1 = min(self.h, int(np.ceil((ch - self.offset_y) / self.zoom)))

        self.canvas.delete("all")
        if x0 >= x1 or y0 >= y1:
            self._update_status(-1, -1)
            return

        rgb = self._compose_rgb()[y0:y1, x0:x1]
        disp_w = max(1, int(round((x1 - x0) * self.zoom)))
        disp_h = max(1, int(round((y1 - y0) * self.zoom)))
        pil_img = Image.fromarray(rgb, mode="RGB").resize((disp_w, disp_h), Image.NEAREST)
        self._tk_img = self.ImageTk.PhotoImage(pil_img)
        dx = self.offset_x + x0 * self.zoom
        dy = self.offset_y + y0 * self.zoom
        self.canvas.create_image(dx, dy, anchor="nw", image=self._tk_img)

        # Draw crisp cell gridlines when zoomed in enough
        if self.show_grid.get() and self.zoom >= 5.0:
            for gx in range(x0, x1 + 1):
                px = self.offset_x + gx * self.zoom
                self.canvas.create_line(px, dy, px, dy + disp_h, fill="#444a54", width=1)
            for gy in range(y0, y1 + 1):
                py = self.offset_y + gy * self.zoom
                self.canvas.create_line(dx, py, dx + disp_w, py, fill="#444a54", width=1)

        self._update_status(-1, -1)


def main():
    parser = argparse.ArgumentParser(
        description="Interactive grid painter to edit a ROS 2 2D map and annotate tunnel zones."
    )
    parser.add_argument("map_positional", nargs="?", default="", help="Optional positional path to map .yaml")
    parser.add_argument("--map", type=str, default="", help="Path to built map .yaml file")
    parser.add_argument(
        "--out",
        type=str,
        default="",
        help="Optional output tunnel mask .yaml path (default: <map_stem>_tunnel_mask.yaml)",
    )
    parser.add_argument(
        "--pcd",
        type=str,
        default="",
        help="Optional companion 3D .pcd file for display-only height-sliced projection overlay",
    )
    parser.add_argument(
        "--pcd-pose",
        type=str,
        default="",
        help="Optional rigid transform 'x,y,z,roll,pitch,yaw' applied to --pcd (auto-read from nav2_params if omitted)",
    )
    parser.add_argument(
        "--auto-mask",
        action="store_true",
        help="Headless mode: auto-generate tunnel mask from 2D map + 3D PCD and exit without GUI",
    )
    parser.add_argument(
        "--auto-dilate",
        type=int,
        default=0,
        help="Optional wall-safe dilation iterations (in cells) for --auto-mask (default: 0)",
    )
    parser.add_argument(
        "--merge",
        action="store_true",
        help="With --auto-mask: merge with existing tunnel mask instead of replacing it",
    )
    parser.add_argument(
        "--clear-base-obstacles",
        action="store_true",
        help="With --auto-mask: clear occupied pixels inside generated tunnel mask (changes map_id; default: False)",
    )
    args = parser.parse_args()

    if args.auto_mask:
        map_yaml = args.map or args.map_positional
        if not map_yaml:
            print("错误: --auto-mask 需要通过 --map 或位置参数指定地图 .yaml", file=sys.stderr)
            sys.exit(2)
        map_path = Path(map_yaml).resolve()
        if not map_path.is_file():
            print(f"错误: 找不到地图文件: {map_path}", file=sys.stderr)
            sys.exit(2)
        mask_path = Path(args.out).resolve() if args.out else default_mask_yaml_path(map_path)
        pcd_path = Path(args.pcd).resolve() if args.pcd else default_pcd_path(map_path)
        if pcd_path is None or not pcd_path.is_file():
            print(f"错误: 找不到对应的 3D PCD 点云文件 (可通过 --pcd 指定): {map_path}", file=sys.stderr)
            sys.exit(2)
        pcd_pose = parse_pose6_str(args.pcd_pose) if args.pcd_pose else default_pcd_pose(map_path)
        base_meta, base_img_path, base_arr = load_map_yaml(map_path)
        orig = base_meta.get("origin", [0.0, 0.0, 0.0])
        origin_yaw = float(orig[2]) if len(orig) >= 3 else 0.0
        res = float(base_meta["resolution"])
        xyz = load_pcd_xyz(pcd_path, pose6=pcd_pose)
        auto_mask, stats = auto_generate_tunnel_mask(
            xyz,
            base_arr,
            float(orig[0]),
            float(orig[1]),
            res,
            origin_yaw=origin_yaw,
            dilate_cells=max(0, int(args.auto_dilate)),
        )
        final_mask = auto_mask
        if args.merge and mask_path.exists():
            existing = load_existing_mask(mask_path, base_arr.shape)
            final_mask = existing | auto_mask
        yaml_out, pgm_out, bak_path, changed = save_tunnel_mask(
            map_path,
            base_meta,
            base_img_path,
            base_arr,
            final_mask,
            mask_path,
            clear_base_map_obstacles=bool(args.clear_base_obstacles),
            write_base_map=False,
        )
        print(
            f"[auto-mask] map={map_path.name} pcd={pcd_path.name} floor_z={stats['floor_z']:+.3f}m "
            f"tunnels={stats['num_tunnels']} cells={stats['num_cells']} "
            f"final_cells={int(np.count_nonzero(final_mask))} "
            f"checked={stats['candidates_checked']}"
        )
        for idx, t in enumerate(stats["tunnels"], 1):
            print(f"  tunnel#{idx}: {t}")
        print(f"[auto-mask] saved: {yaml_out} | {pgm_out}")
        if bak_path is not None:
            print(f"[auto-mask] base map cleared {changed} px (backup: {bak_path})")
        sys.exit(0)

    import tkinter as tk
    from tkinter import filedialog

    root = tk.Tk()
    map_yaml = args.map or args.map_positional
    if not map_yaml:
        default_dir = (
            Path(__file__).resolve().parents[2]
            / "src/pb2025_sentry_nav/pb2025_nav_bringup/map/simulation"
        )
        initialdir = str(default_dir) if default_dir.is_dir() else os.getcwd()
        root.withdraw()
        map_yaml = filedialog.askopenfilename(
            title="选择已建好的 2D 地图 YAML",
            initialdir=initialdir,
            filetypes=[("ROS Map YAML", "*.yaml"), ("All files", "*.*")],
        )
        root.deiconify()
        if not map_yaml:
            print("未选择地图文件，已退出。")
            sys.exit(0)

    map_path = Path(map_yaml).resolve()
    mask_path = Path(args.out).resolve() if args.out else default_mask_yaml_path(map_path)
    pcd_path = Path(args.pcd).resolve() if args.pcd else None
    pcd_pose = parse_pose6_str(args.pcd_pose) if args.pcd_pose else None
    TunnelMaskPainterApp(root, map_path, mask_path, pcd_path=pcd_path, pcd_pose=pcd_pose)
    root.mainloop()


if __name__ == "__main__":
    main()
