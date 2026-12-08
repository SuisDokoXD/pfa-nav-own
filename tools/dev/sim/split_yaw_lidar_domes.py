#!/usr/bin/env python3
"""Split ONLY the two 360-deg Livox Mid-360 optical/protective domes out of yaw_link.stl.

Generates two binary STL files in the same directory while keeping yaw_link.stl untouched:
  - yaw_link_body.stl        : All opaque mechanical structures (turret, barrel, motors,
                               camera, brackets, Mid-360 metal bases & mounting flanges).
  - yaw_link_lidar_domes.stl : ONLY the two concentric double-walled 360-deg optical +
                               protective domes (~2.50% of triangles), flagged with
                               <visibility_flags>1</visibility_flags> in SDF so ONLY they
                               are transparent to Ignition Gazebo gpu_lidar rays.

Also runs an exact vectorized 3D Moller-Trumbore ray-triangle occlusion check from both
official Mid-360 optical centers (+47.0 mm above base) to assert zero stray internal shards.
"""

from __future__ import annotations

import argparse
import math
import pathlib
import struct
import sys
import numpy as np

# Exact CAD constants verified against dongbu/visual/yaw_link.stl (0.01 deg / 0.02 mm):
YAW_CAD_DEG = -17.5444
TILT_B_ROLL_DEG = -30.0
# Concentric inner (r=22.1 mm) / outer (r=29.0 mm) sphere centers in turret-aligned (+X barrel) frame (m):
DOME_A_CTR_TURRET_M = np.array([0.13046, -0.15799, 0.07580], dtype=np.float64)
DOME_B_CTR_TURRET_M = np.array([-0.11418, 0.17690, 0.07957], dtype=np.float64)
# Official Livox Mid-360 optical origin is +47.0 mm above the base plate (z_bot = -39.2 mm -> dz = +7.7 mm):
OPTICAL_DZ_M = 0.0077

# Strict native-frame dome cut envelope (centered on each dome's sphere center, meters):
OUTER_R_MAX_M = 0.0365
OUTER_Z_MIN_M = -0.0025
OUTER_R_VERT_MARGIN_M = 0.0020
OUTER_Z_VERT_MARGIN_M = 0.0030

INNER_R_MAX_M = 0.0320
INNER_Z_MIN_M = -0.0080
INNER_R_VERT_MARGIN_M = 0.0020
INNER_Z_VERT_MARGIN_M = 0.0030

STL_DTYPE = np.dtype([
    ("n", "<f4", 3),
    ("v0", "<f4", 3),
    ("v1", "<f4", 3),
    ("v2", "<f4", 3),
    ("attr", "<u2"),
])


def rot_x(rad: float) -> np.ndarray:
    c, s = math.cos(rad), math.sin(rad)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)


def rot_z(rad: float) -> np.ndarray:
    c, s = math.cos(rad), math.sin(rad)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def sensor_frames_in_yaw_link():
    yaw_rad = math.radians(YAW_CAD_DEG)
    roll_b_rad = math.radians(TILT_B_ROLL_DEG)
    r_turret = rot_z(yaw_rad)
    r_a = r_turret
    r_b = r_turret @ rot_x(roll_b_rad)
    c_a = r_turret @ DOME_A_CTR_TURRET_M
    c_b = r_turret @ DOME_B_CTR_TURRET_M
    o_a = c_a + r_a @ np.array([0.0, 0.0, OPTICAL_DZ_M])
    o_b = c_b + r_b @ np.array([0.0, 0.0, OPTICAL_DZ_M])
    return c_a, r_a, o_a, c_b, r_b, o_b, yaw_rad, roll_b_rad


def load_binary_stl(path: pathlib.Path) -> np.ndarray:
    data = path.read_bytes()
    if len(data) < 84:
        raise ValueError(f"{path}: file too small to be a binary STL ({len(data)} bytes)")
    ntri = struct.unpack_from("<I", data, 80)[0]
    expected = 84 + ntri * 50
    if len(data) != expected:
        raise ValueError(f"{path}: expected {expected} bytes for {ntri} tris, got {len(data)}")
    return np.frombuffer(data, dtype=STL_DTYPE, offset=84, count=ntri).copy()


def write_binary_stl(path: pathlib.Path, arr: np.ndarray, header_text: str) -> None:
    hdr = header_text.encode("ascii", errors="replace")[:80].ljust(80, b"\x00")
    with path.open("wb") as f:
        f.write(hdr)
        f.write(struct.pack("<I", len(arr)))
        f.write(np.ascontiguousarray(arr, dtype=STL_DTYPE).tobytes())


def extract_vertices(arr: np.ndarray) -> np.ndarray:
    return np.stack([arr["v0"], arr["v1"], arr["v2"]], axis=1).astype(np.float64)


def decimate_binary_stl_array(arr: np.ndarray, target_tris: int) -> np.ndarray:
    """Volume-preserving quadric edge-collapse decimation via VTK (merges duplicate STL verts)."""
    if target_tris <= 0 or len(arr) <= target_tris:
        return arr
    import tempfile
    import vtk
    from vtk.util import numpy_support

    with tempfile.NamedTemporaryFile(suffix=".stl") as tmp:
        write_binary_stl(pathlib.Path(tmp.name), arr, "tmp_in")
        rdr = vtk.vtkSTLReader()
        rdr.SetFileName(tmp.name)
        rdr.Update()
        clean = vtk.vtkCleanPolyData()
        clean.SetInputData(rdr.GetOutput())
        clean.SetTolerance(1e-5)
        clean.Update()
        n_clean = max(1, clean.GetOutput().GetNumberOfCells())
        red = max(0.0, min(0.98, 1.0 - float(target_tris) / float(n_clean)))
        dec = vtk.vtkQuadricDecimation()
        dec.SetInputData(clean.GetOutput())
        dec.SetTargetReduction(red)
        dec.VolumePreservationOn()
        dec.Update()
        tri_filt = vtk.vtkTriangleFilter()
        tri_filt.SetInputData(dec.GetOutput())
        tri_filt.Update()
        poly = tri_filt.GetOutput()

    pts = numpy_support.vtk_to_numpy(poly.GetPoints().GetData()).astype(np.float32)
    cells = numpy_support.vtk_to_numpy(poly.GetPolys().GetData()).reshape(-1, 4)[:, 1:4]
    v0, v1, v2 = pts[cells[:, 0]], pts[cells[:, 1]], pts[cells[:, 2]]
    cr = np.cross(v1 - v0, v2 - v0).astype(np.float64)
    nlen = np.linalg.norm(cr, axis=1, keepdims=True)
    normals = np.where(nlen > 1e-12, cr / np.maximum(nlen, 1e-12), 0.0).astype(np.float32)
    out = np.zeros(len(cells), dtype=STL_DTYPE)
    out["n"] = normals
    out["v0"] = v0
    out["v1"] = v1
    out["v2"] = v2
    return out


def compute_dome_mask(tris: np.ndarray, c_a: np.ndarray, r_a: np.ndarray,
                      c_b: np.ndarray, r_b: np.ndarray) -> np.ndarray:
    is_dome = np.zeros(len(tris), dtype=bool)
    for center, rot in ((c_a, r_a), (c_b, r_b)):
        v_loc = (tris - center) @ rot  # (N, 3, 3)
        r_v = np.hypot(v_loc[:, :, 0], v_loc[:, :, 1])
        z_v = v_loc[:, :, 2]
        c_loc = v_loc.mean(axis=1)
        r_c = np.hypot(c_loc[:, 0], c_loc[:, 1])
        z_c = c_loc[:, 2]
        m_out = (
            (z_c >= OUTER_Z_MIN_M)
            & (r_c <= OUTER_R_MAX_M)
            & (z_v.min(axis=1) >= OUTER_Z_MIN_M - OUTER_Z_VERT_MARGIN_M)
            & (r_v.max(axis=1) <= OUTER_R_MAX_M + OUTER_R_VERT_MARGIN_M)
        )
        m_in = (
            (z_c >= INNER_Z_MIN_M)
            & (r_c <= INNER_R_MAX_M)
            & (z_v.min(axis=1) >= INNER_Z_MIN_M - INNER_Z_VERT_MARGIN_M)
            & (r_v.max(axis=1) <= INNER_R_MAX_M + INNER_R_VERT_MARGIN_M)
        )
        is_dome |= m_out | m_in
    return is_dome


def raycast_fov(
    origin: np.ndarray,
    r_sensor: np.ndarray,
    tris: np.ndarray,
    n_az: int = 360,
    n_el: int = 32,
    el_min_deg: float = -7.0,
    el_max_deg: float = 52.0,
    max_range: float = 1.5,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    vt = (tris - origin) @ r_sensor
    tmin = vt.min(axis=1)
    tmax = vt.max(axis=1)
    r_near = np.linalg.norm(np.maximum(0.0, np.maximum(tmin, -tmax)), axis=1)
    vt = vt[r_near <= max_range]

    tan_lo = math.tan(math.radians(el_min_deg - 2.0))
    r_v_max = np.hypot(vt[:, :, 0], vt[:, :, 1]).max(axis=1)
    z_v_max = vt[:, :, 2].max(axis=1)
    vt = vt[z_v_max >= tan_lo * r_v_max - 1e-4]

    az_deg = np.linspace(-180.0, 180.0, n_az, endpoint=False)
    el_deg = np.linspace(el_min_deg, el_max_deg, n_el)
    az_grid, el_grid = np.meshgrid(np.radians(az_deg), np.radians(el_deg))
    dirs = np.stack(
        [np.cos(el_grid) * np.cos(az_grid), np.cos(el_grid) * np.sin(az_grid), np.sin(el_grid)],
        axis=-1,
    ).reshape(-1, 3)
    hit_t = np.full(len(dirs), np.inf, dtype=np.float64)

    v0 = vt[:, 0, :]
    e1 = vt[:, 1, :] - v0
    e2 = vt[:, 2, :] - v0
    tc = vt.mean(axis=1)
    tc_r = np.linalg.norm(tc, axis=1)
    brad = np.maximum(
        np.linalg.norm(vt[:, 0] - tc, axis=1),
        np.maximum(np.linalg.norm(vt[:, 1] - tc, axis=1), np.linalg.norm(vt[:, 2] - tc, axis=1)),
    )
    near_mask = tc_r <= brad + 0.005
    az_all = np.degrees(np.arctan2(dirs[:, 1], dirs[:, 0]))
    eps = 1e-9

    for a0 in range(-180, 180, 20):
        a1 = a0 + 20
        rm = (az_all >= a0) & (az_all < a1)
        d_chunk = dirs[rm]
        if len(d_chunk) == 0:
            continue
        amid = math.radians(0.5 * (a0 + a1))
        hw = math.radians(10.5)
        nx, ny = math.cos(amid), math.sin(amid)
        px = tc[:, 0] * nx + tc[:, 1] * ny
        py = np.abs(-tc[:, 0] * ny + tc[:, 1] * nx)
        in_wedge = near_mask | ((px * math.sin(hw) + brad >= py * math.cos(hw)) & (px + brad >= 0.0))
        idx_t = np.nonzero(in_wedge)[0]
        if len(idx_t) == 0:
            continue
        t_best = np.full(len(d_chunk), np.inf, dtype=np.float64)
        for s in range(0, len(idx_t), 3000):
            ii = idx_t[s : s + 3000]
            v0_b, e1_b, e2_b = v0[ii], e1[ii], e2[ii]
            q_b = np.cross(e1_b, v0_b)  # (-v0) x e1, independent of ray dir
            t_num = (q_b * e2_b).sum(axis=1)
            for ks in range(0, len(d_chunk), 80):
                dk = d_chunk[ks : ks + 80]
                p0 = dk[:, None, 1] * e2_b[None, :, 2] - dk[:, None, 2] * e2_b[None, :, 1]
                p1 = dk[:, None, 2] * e2_b[None, :, 0] - dk[:, None, 0] * e2_b[None, :, 2]
                p2 = dk[:, None, 0] * e2_b[None, :, 1] - dk[:, None, 1] * e2_b[None, :, 0]
                det = p0 * e1_b[None, :, 0] + p1 * e1_b[None, :, 1] + p2 * e1_b[None, :, 2]
                valid = np.abs(det) > eps
                inv_det = np.where(valid, 1.0 / np.where(valid, det, 1.0), 0.0)
                u = -(p0 * v0_b[None, :, 0] + p1 * v0_b[None, :, 1] + p2 * v0_b[None, :, 2]) * inv_det
                valid &= (u >= 0.0) & (u <= 1.0)
                if not valid.any():
                    continue
                v = (
                    dk[:, None, 0] * q_b[None, :, 0]
                    + dk[:, None, 1] * q_b[None, :, 1]
                    + dk[:, None, 2] * q_b[None, :, 2]
                ) * inv_det
                valid &= (v >= 0.0) & (u + v <= 1.0)
                if not valid.any():
                    continue
                tval = t_num[None, :] * inv_det
                valid &= (tval > 1e-4) & (tval < max_range)
                if not valid.any():
                    continue
                tb = np.where(valid, tval, np.inf).min(axis=1)
                t_best[ks : ks + 80] = np.minimum(t_best[ks : ks + 80], tb)
        hit_t[rm] = t_best

    return az_deg, el_deg, hit_t.reshape(n_el, n_az)


def verify_split(orig_body_arr: np.ndarray, body_arr: np.ndarray, dome_arr: np.ndarray,
                 orig_count: int,
                 c_a: np.ndarray, r_a: np.ndarray, o_a: np.ndarray,
                 c_b: np.ndarray, r_b: np.ndarray, o_b: np.ndarray) -> None:
    if len(orig_body_arr) + len(dome_arr) != orig_count:
        raise AssertionError(
            f"Triangle conservation failed: {len(orig_body_arr)} + {len(dome_arr)} != {orig_count}"
        )
    if not (2500 <= len(dome_arr) <= 5000):
        raise AssertionError(f"Unexpected dome triangle count: {len(dome_arr)}")

    body_tris = extract_vertices(body_arr)
    _, el_a, hit_a = raycast_fov(o_a, r_a, body_tris, n_az=360, n_el=32)
    _, el_b, hit_b = raycast_fov(o_b, r_b, body_tris, n_az=360, n_el=32)

    mismatch_a = 0.0
    mismatch_b = 0.0
    if len(body_arr) != len(orig_body_arr):
        ref_tris = extract_vertices(orig_body_arr)
        _, _, ref_a = raycast_fov(o_a, r_a, ref_tris, n_az=360, n_el=32)
        _, _, ref_b = raycast_fov(o_b, r_b, ref_tris, n_az=360, n_el=32)
        mismatch_a = 100.0 * float((np.isinf(ref_a) != np.isinf(hit_a)).mean())
        mismatch_b = 100.0 * float((np.isinf(ref_b) != np.isinf(hit_b)).mean())

    shard_a = int((hit_a < 0.045).sum())
    shard_b = int((hit_b < 0.045).sum())
    open_a_3d = 100.0 * float(np.isinf(hit_a).mean())
    open_b_3d = 100.0 * float(np.isinf(hit_b).mean())
    el0_a = int(np.argmin(np.abs(el_a)))
    open_a_h = 100.0 * float(np.isinf(hit_a[el0_a]).mean())

    # Instantaneous world el=0 deg coverage union in turret frame:
    az_d, _, ha0 = raycast_fov(o_a, r_a, body_tris, n_az=360, n_el=1, el_min_deg=0.0, el_max_deg=0.0)
    _, _, hb0 = raycast_fov(o_b, r_a, body_tris, n_az=360, n_el=1, el_min_deg=0.0, el_max_deg=0.0)
    az_r = np.radians(az_d)
    d_t = np.stack([np.cos(az_r), np.sin(az_r), np.zeros_like(az_r)], axis=-1)
    d_b = d_t @ rot_x(math.radians(TILT_B_ROLL_DEG))
    el_b_deg = np.degrees(np.arcsin(np.clip(d_b[:, 2], -1.0, 1.0)))
    in_b_fov = (el_b_deg >= -7.0) & (el_b_deg <= 52.0)
    open_a0 = np.isinf(ha0[0])
    open_b0 = np.isinf(hb0[0]) & in_b_fov
    open_union_h = 100.0 * float((open_a0 | open_b0).mean())

    print(
        f"[VERIFY] tris: orig={orig_count}, raw_body={len(orig_body_arr)}, "
        f"out_body={len(body_arr)}, domes={len(dome_arr)} "
        f"({100.0 * len(dome_arr) / orig_count:.2f}%)"
    )
    print(
        f"[VERIFY] Dome A (horiz): 3D open={open_a_3d:.2f}%, el=0 open={open_a_h:.1f}%, "
        f"min_hit={np.min(hit_a)*1000.0:.1f} mm, shards(<45mm)={shard_a}, decim_mismatch={mismatch_a:.2f}%"
    )
    print(
        f"[VERIFY] Dome B (-30dg): 3D open={open_b_3d:.2f}%, world el=0 open={100.0*open_b0.mean():.1f}%, "
        f"min_hit={np.min(hit_b)*1000.0:.1f} mm, shards(<45mm)={shard_b}, decim_mismatch={mismatch_b:.2f}%"
    )
    print(
        f"[VERIFY] Dual union (world el=0): open={open_union_h:.1f}%, "
        f"rotating dual-blind={100.0 - open_union_h:.1f}%"
    )

    assert shard_a == 0, f"Dome A has {shard_a} stray internal shard hits (<45 mm)!"
    assert shard_b == 0, f"Dome B has {shard_b} stray internal shard hits (<45 mm)!"
    assert mismatch_a <= 0.25, f"Dome A decimation ray mismatch too high: {mismatch_a:.2f}%"
    assert mismatch_b <= 0.25, f"Dome B decimation ray mismatch too high: {mismatch_b:.2f}%"
    assert 45.0 <= open_a_h <= 55.0, f"Unexpected Dome A horizontal open FOV: {open_a_h:.1f}%"
    assert 78.0 <= open_a_3d <= 86.0, f"Unexpected Dome A 3D open FOV: {open_a_3d:.1f}%"
    assert 95.0 <= open_b_3d <= 100.0, f"Unexpected Dome B 3D open FOV: {open_b_3d:.1f}%"
    assert 94.0 <= open_union_h <= 99.5, f"Unexpected dual el=0 union FOV: {open_union_h:.1f}%"
    print("[VERIFY] ALL ASSERTIONS PASSED.")


def main() -> int:
    repo_root = pathlib.Path(__file__).resolve().parents[3]
    default_dir = repo_root / "src/new_sentry_description/meshes/dongbu/visual"

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=pathlib.Path, default=default_dir / "yaw_link.stl")
    parser.add_argument("--body-out", type=pathlib.Path, default=default_dir / "yaw_link_body.stl")
    parser.add_argument(
        "--domes-out", type=pathlib.Path, default=default_dir / "yaw_link_lidar_domes.stl"
    )
    parser.add_argument(
        "--body-target-tris",
        type=int,
        default=20000,
        help="Target triangle count for yaw_link_body.stl quadric decimation (0 disables).",
    )
    parser.add_argument(
        "--no-chassis-decimate",
        action="store_true",
        help="Skip generating decimated *_opaque.stl siblings for base_link/leg_carrier/omni_wheel.",
    )
    parser.add_argument(
        "--verify-only",
        action="store_true",
        help="Do not overwrite output STLs; verify existing split files against input STL.",
    )
    parser.add_argument(
        "--skip-raycast",
        action="store_true",
        help="Skip 3D Moller-Trumbore raycast self-check (faster regeneration).",
    )
    args = parser.parse_args()

    c_a, r_a, o_a, c_b, r_b, o_b, yaw_rad, roll_b_rad = sensor_frames_in_yaw_link()
    orig_arr = load_binary_stl(args.input)
    orig_tris = extract_vertices(orig_arr)
    is_dome = compute_dome_mask(orig_tris, c_a, r_a, c_b, r_b)
    raw_body_arr = orig_arr[~is_dome]

    if args.verify_only:
        body_arr = load_binary_stl(args.body_out)
        dome_arr = load_binary_stl(args.domes_out)
    else:
        body_arr = decimate_binary_stl_array(raw_body_arr, args.body_target_tris)
        dome_arr = orig_arr[is_dome]
        write_binary_stl(
            args.body_out,
            body_arr,
            f"dongbu yaw_link opaque body ({len(body_arr)} tris, split_yaw_lidar_domes.py)",
        )
        write_binary_stl(
            args.domes_out,
            dome_arr,
            "dongbu yaw_link dual Mid-360 optical domes (visibility_flags=1)",
        )
        print(f"Wrote {args.body_out} ({len(raw_body_arr)} -> {len(body_arr)} tris)")
        print(f"Wrote {args.domes_out} ({len(dome_arr)} tris)")

        if not args.no_chassis_decimate:
            mesh_dir = args.input.parent
            for stem, target in (("base_link", 15000), ("leg_carrier", 3000), ("omni_wheel", 3000)):
                src_p = mesh_dir / f"{stem}.stl"
                dst_p = mesh_dir / f"{stem}_opaque.stl"
                src_arr = load_binary_stl(src_p)
                dec_arr = decimate_binary_stl_array(src_arr, target)
                write_binary_stl(
                    dst_p,
                    dec_arr,
                    f"dongbu {stem} gpu_lidar-fast opaque mesh ({len(dec_arr)} tris)",
                )
                print(f"Wrote {dst_p} ({len(src_arr)} -> {len(dec_arr)} tris)")

    ext_t = o_b - o_a
    print(
        f"[SDF] livox_horizontal_link: {o_a[0]:.4f} {o_a[1]:.4f} {o_a[2]:.4f} 0 0 0"
    )
    print(
        f"[SDF] livox_tilted_link    : {o_b[0]:.4f} {o_b[1]:.4f} {o_b[2]:.4f} "
        f"{roll_b_rad:.6f} 0 {yaw_rad:.6f}"
    )
    print(
        f"[CFG] extra_pcd_extrinsic  : [{ext_t[0]:.4f}, {ext_t[1]:.4f}, {ext_t[2]:.4f}, "
        f"{roll_b_rad:.6f}, 0.0, {yaw_rad:.6f}]"
    )

    if not args.skip_raycast:
        verify_split(raw_body_arr, body_arr, dome_arr, len(orig_arr), c_a, r_a, o_a, c_b, r_b, o_b)
    return 0


if __name__ == "__main__":
    sys.exit(main())
