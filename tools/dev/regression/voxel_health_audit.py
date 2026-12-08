#!/usr/bin/env python3
"""3-metric voxel_clearance perception health audit + optional 2D SLAM map quality audit.

Metrics checked against `[STATS]` lines logged by voxel_clearance_node (`log_classify_stats=true`):
  1. NOISE              (near/far hard obstacle counts, ovhF p95, tilted LiDAR drops)
  2. FLAT_GROUND->WALL  (flat-frame st_live, slab p95, st_mem p95, non-lift base_z jumps, low2obs)
  3. SLOPE->WALL        (slope-frame near, st_live, slab p50/p90/f>=35, slp p95, ovhL p95)

Usage:
  python3 tools/regression/voxel_health_audit.py --log <nav.log> [--tag NAME] [--profile prior|slam_spin]
  python3 tools/regression/voxel_health_audit.py --log <nav.log> --json <results.json> --map-prefix <map_base>
"""

import argparse
import json
import os
import re
import sys

STATS_PATTERN = re.compile(
    r"\[STATS\] t=([0-9.]+) base_z=([+-]?[0-9.]+) lio_z=([+-]?[0-9.]+) loff=([0-9.]+) "
    r"pos=(\d+) xfm=(\d+) frz=(\d+) low2obs=(\d+) \| "
    r"hard=(\d+)\(n=(\d+),f=(\d+)\) thick=(\d+) st_live=(\d+) st_mem=(\d+) "
    r"slab=(\d+) slp=(\d+) ovhL=(\d+) ovhF=(\d+) lc=(\d+) free=(\d+)"
)

PROFILES = {
    "prior": {
        "near_p50": 320, "near_p95": 470,
        "far_p50": 540, "far_p95": 1050,
        "ovhf_p95": 95, "tilted_drops": 10,
        "flat_st_live_p50": 430, "flat_st_live_p95": 760,
        "flat_slab_p95": 25, "flat_st_mem_p95": 180,
        "bz_jumps": 30,
        "slope_near_p95": 430, "slope_st_live_p95": 760,
        "slope_slab_p50": 15, "slope_slab_p90": 35, "high_slab_frames": 45,
        "slope_slp_p95": 35, "slope_ovhl_p95": 260,
    },
    # Mapless SLAM with continuous 1.5 rad/s gimbal spin sweeps distant walls/ramps faster,
    # raising far-field p95 while keeping near-field, slab, low2obs, and bz_jumps strictly tight.
    "slam_spin": {
        "near_p50": 320, "near_p95": 470,
        "far_p50": 540, "far_p95": 1300,
        "ovhf_p95": 160, "tilted_drops": 10,
        "flat_st_live_p50": 460, "flat_st_live_p95": 900,
        "flat_slab_p95": 25, "flat_st_mem_p95": 180,
        "bz_jumps": 30,
        "slope_near_p95": 430, "slope_st_live_p95": 900,
        "slope_slab_p50": 15, "slope_slab_p90": 35, "high_slab_frames": 45,
        "slope_slp_p95": 35, "slope_ovhl_p95": 320,
    },
}


def pct(vals):
    if not vals:
        return {"p50": 0, "p90": 0, "p95": 0, "max": 0}
    s = sorted(vals)
    return {
        "p50": s[len(s) // 2],
        "p90": s[min(len(s) - 1, int(len(s) * 0.90))],
        "p95": s[min(len(s) - 1, int(len(s) * 0.95))],
        "max": s[-1],
    }


def audit_slam_map(map_prefix):
    pgm_path = f"{map_prefix}.pgm"
    yaml_path = f"{map_prefix}.yaml"
    if not (os.path.exists(pgm_path) and os.path.exists(yaml_path)):
        return {}
    try:
        import numpy as np
        from PIL import Image
    except ImportError:
        print("WARN: numpy/Pillow unavailable; skipping 2D map speckle audit.", file=sys.stderr)
        return {}

    img = np.asarray(Image.open(pgm_path))
    height, width = img.shape
    occ = img < 50
    free = img > 220
    unk = (~occ) & (~free)
    padded = np.pad(occ.astype(np.int32), 1, mode="constant")
    nb = (
        padded[:-2, :-2] + padded[:-2, 1:-1] + padded[:-2, 2:]
        + padded[1:-1, :-2] + padded[1:-1, 2:]
        + padded[2:, :-2] + padded[2:, 1:-1] + padded[2:, 2:]
    )
    isolated = int((occ & (nb == 0)).sum())
    tiny_speck = int((occ & (nb <= 1)).sum())
    occ_cnt = int(occ.sum())
    free_cnt = int(free.sum())
    map_audit = {
        "shape": [height, width],
        "occupied_cells": occ_cnt,
        "free_cells": free_cnt,
        "unknown_cells": int(unk.sum()),
        "isolated_1px_speckles": isolated,
        "tiny_speckles_le_1nb": tiny_speck,
        "speckle_ratio_pct": round(100.0 * isolated / max(1, occ_cnt), 2),
    }

    rgb = np.zeros((height, width, 3), dtype=np.uint8)
    rgb[:, :] = [195, 195, 195]
    rgb[free] = [255, 255, 255]
    rgb[occ] = [15, 15, 15]
    rgb[occ & (nb == 0)] = [240, 40, 40]
    preview_path = f"{map_prefix}_preview.png"
    Image.fromarray(rgb).save(preview_path)
    print(f"\n=== 2D SLAM MAP QUALITY AUDIT ({width}x{height}) ===")
    print(
        f"  occupied={occ_cnt} free={free_cnt} unknown={int(unk.sum())} | "
        f"isolated_1px_noise={isolated} ({map_audit['speckle_ratio_pct']}%) tiny_le1nb={tiny_speck}"
    )
    print(f"  preview saved: {preview_path}")
    return map_audit


def main():
    parser = argparse.ArgumentParser(description="Audit voxel_clearance 3-metric health from a nav log.")
    parser.add_argument("--log", required=True, help="Path to navigation log file containing [STATS] lines.")
    parser.add_argument("--tag", default="run", help="Run label printed in report headers.")
    parser.add_argument("--json", dest="json_path", default="", help="Optional results JSON to update in-place.")
    parser.add_argument("--map-prefix", default="", help="Optional saved 2D map prefix (without .pgm/.yaml).")
    parser.add_argument("--profile", choices=sorted(PROFILES.keys()), default="prior", help="Threshold profile.")
    parser.add_argument("--show-locks", action="store_true", help="Print gimbal forward-lock and stall/hold lines.")
    parser.add_argument("--show-table", action="store_true", help="Print per-counter p50/p95/max breakdown table.")
    args = parser.parse_args()

    if not os.path.isfile(args.log):
        print(f"ERROR: log file not found: {args.log}", file=sys.stderr)
        return 2

    th = PROFILES[args.profile]
    # Row indices:
    # 0:t 1:base_z 2:lio_z 3:loff 4:pos 5:xfm 6:frz 7:low2obs
    # 8:hard 9:near 10:far 11:thick 12:st_live 13:st_mem 14:slab 15:slp 16:ovhL 17:ovhF 18:lc 19:free
    rows = []
    collisions = 0
    failed_progress = 0
    tilted_drops = 0
    locks = []
    warns_ta = []
    with open(args.log, encoding="utf-8", errors="replace") as f:
        for line in f:
            if "Collision detected" in line:
                collisions += 1
            if "Failed to make progress" in line:
                failed_progress += 1
            if "Secondary lidar" in line and "did not arrive" in line:
                tilted_drops += 1
            if args.show_locks and "Gimbal forward-locked" in line:
                locks.append(re.sub(r"^.*sim_cboard_emulator\]:\s*", "", line.strip()))
            if args.show_locks and any(
                k in line for k in ("HOLD_ALIGNED", "BACK_OUT", "TRAVERSE_RAMP_STALL", "TRAVERSE_CENTER_TIMEOUT", "belly-stalled")
            ):
                warns_ta.append(line.strip()[:140])
            m = STATS_PATTERN.search(line)
            if m:
                rows.append(tuple(float(x) if i < 4 else int(x) for i, x in enumerate(m.groups())))

    low2obs_frames = sum(1 for r in rows if r[7] == 1)
    summary = {
        "frames": len(rows),
        "low2obs_frames": low2obs_frames,
        "collision_stops": collisions,
        "failed_progress": failed_progress,
        "tilted_lidar_drops": tilted_drops,
    }
    print(
        f"Total STATS frames={len(rows)}, low2obs=1 frames={low2obs_frames}, "
        f"collision_stops={collisions}, failed_progress={failed_progress}"
    )
    if rows:
        counters = [
            ("hard", 8), ("near", 9), ("far", 10), ("st_live", 12), ("st_mem", 13),
            ("slab", 14), ("slp", 15), ("ovhL", 16), ("ovhF", 17), ("lc", 18),
        ]
        for name, idx in counters:
            st = pct([r[idx] for r in rows])
            summary[name] = st
            if args.show_table:
                print(f"  {name:8s}: p50={st['p50']:4d} p95={st['p95']:4d} max={st['max']:4d}")

    if args.show_locks:
        print(f"Gimbal forward-locks ({len(locks)}):")
        for item in locks:
            print(" ", item)
        print(f"Stall/Abort/Hold events ({len(warns_ta)}):")
        for item in warns_ta[:10]:
            print(" ", item)

    flat_rows, slope_rows = [], []
    non_lift_bz_jumps = 0
    n = len(rows)
    for i in range(n):
        if i > 0:
            same_pos = (rows[i][4] == rows[i - 1][4]) and (abs(rows[i][3] - rows[i - 1][3]) < 0.01)
            if same_pos and abs(rows[i][1] - rows[i - 1][1]) > 0.04:
                non_lift_bz_jumps += 1
        win = rows[max(0, i - 5):min(n, i + 6)]
        if any(r[4] != rows[i][4] or abs(r[3] - rows[i][3]) >= 0.01 for r in win):
            continue
        if max(r[1] for r in win) - min(r[1] for r in win) >= 0.06:
            slope_rows.append(rows[i])
        else:
            flat_rows.append(rows[i])

    m1_near = pct([r[9] for r in rows])
    m1_far = pct([r[10] for r in rows])
    m1_ovhf = pct([r[17] for r in rows])
    m1_warns = []
    if m1_near["p50"] > th["near_p50"] or m1_near["p95"] > th["near_p95"]:
        m1_warns.append(f"near high ({m1_near['p50']}/{m1_near['p95']})")
    if m1_far["p50"] > th["far_p50"] or m1_far["p95"] > th["far_p95"]:
        m1_warns.append(f"far high ({m1_far['p50']}/{m1_far['p95']})")
    if m1_ovhf["p95"] > th["ovhf_p95"]:
        m1_warns.append(f"ovhF p95 high ({m1_ovhf['p95']})")
    if tilted_drops > th["tilted_drops"]:
        m1_warns.append(f"tilted_drops={tilted_drops}")

    m2_st_live = pct([r[12] for r in flat_rows])
    m2_st_mem = pct([r[13] for r in flat_rows])
    m2_slab = pct([r[14] for r in flat_rows])
    m2_warns = []
    if m2_st_live["p50"] > th["flat_st_live_p50"] or m2_st_live["p95"] > th["flat_st_live_p95"]:
        m2_warns.append(f"FLAT st_live high ({m2_st_live['p50']}/{m2_st_live['p95']})")
    if m2_slab["p95"] > th["flat_slab_p95"]:
        m2_warns.append(f"FLAT slab p95 high ({m2_slab['p95']})")
    if m2_st_mem["p95"] > th["flat_st_mem_p95"]:
        m2_warns.append(f"FLAT st_mem p95 high ({m2_st_mem['p95']})")
    if non_lift_bz_jumps > th["bz_jumps"]:
        m2_warns.append(f"non_lift_bz_jumps={non_lift_bz_jumps}")
    if low2obs_frames > 0:
        m2_warns.append(f"low2obs_frames={low2obs_frames}")

    m3_near = pct([r[9] for r in slope_rows])
    m3_st_live = pct([r[12] for r in slope_rows])
    m3_slab = pct([r[14] for r in slope_rows])
    m3_slp = pct([r[15] for r in slope_rows])
    m3_ovhl = pct([r[16] for r in slope_rows])
    high_slab_frames = sum(1 for r in rows if r[14] >= 35)
    m3_warns = []
    if m3_near["p95"] > th["slope_near_p95"]:
        m3_warns.append(f"SLOPE near p95 high ({m3_near['p95']})")
    if m3_st_live["p95"] > th["slope_st_live_p95"]:
        m3_warns.append(f"SLOPE st_live p95 high ({m3_st_live['p95']})")
    if (
        m3_slab["p50"] > th["slope_slab_p50"]
        or m3_slab["p90"] > th["slope_slab_p90"]
        or high_slab_frames > th["high_slab_frames"]
    ):
        m3_warns.append(f"SLOPE slab high (p50={m3_slab['p50']},p90={m3_slab['p90']},f>=35={high_slab_frames})")
    if m3_slp["p95"] > th["slope_slp_p95"]:
        m3_warns.append(f"SLOPE slp p95 high ({m3_slp['p95']})")
    if m3_ovhl["p95"] > th["slope_ovhl_p95"]:
        m3_warns.append(f"SLOPE ovhL p95 high ({m3_ovhl['p95']})")

    voxel_health = {
        "profile": args.profile,
        "flat_frames": len(flat_rows),
        "slope_frames": len(slope_rows),
        "metric1_noise": {
            "status": "PASS" if not m1_warns else "WARN",
            "near": m1_near, "far": m1_far, "ovhF": m1_ovhf,
            "tilted_lidar_drops": tilted_drops, "warnings": m1_warns,
        },
        "metric2_flat_ground_as_wall": {
            "status": "PASS" if not m2_warns else "WARN",
            "flat_st_live": m2_st_live, "flat_slab": m2_slab, "flat_st_mem": m2_st_mem,
            "non_lift_bz_jumps_gt_4cm": non_lift_bz_jumps,
            "low2obs_frames": low2obs_frames, "warnings": m2_warns,
        },
        "metric3_slope_as_wall": {
            "status": "PASS" if not m3_warns else "WARN",
            "slope_near": m3_near, "slope_st_live": m3_st_live,
            "slope_slab": m3_slab, "high_slab_frames_ge_35": high_slab_frames,
            "slope_slp": m3_slp, "slope_ovhL": m3_ovhl,
            "warnings": m3_warns,
        },
    }

    print(
        f"\n=== VOXEL HEALTH AUDIT (3-METRIC CHECK) [{args.tag}] "
        f"(profile={args.profile}, flat={len(flat_rows)}f, slope={len(slope_rows)}f) ==="
    )
    print(
        f"  [1. NOISE]              [{voxel_health['metric1_noise']['status']}] "
        f"near={m1_near['p50']}/{m1_near['p95']}(max={m1_near['max']}) "
        f"far={m1_far['p50']}/{m1_far['p95']}(max={m1_far['max']}) "
        f"ovhF_p95={m1_ovhf['p95']} tilted_drops={tilted_drops}"
        + (f"  WARN: {'; '.join(m1_warns)}" if m1_warns else "")
    )
    print(
        f"  [2. FLAT_GROUND->WALL]  [{voxel_health['metric2_flat_ground_as_wall']['status']}] "
        f"st_live={m2_st_live['p50']}/{m2_st_live['p95']} slab_p95={m2_slab['p95']}(max={m2_slab['max']}) "
        f"st_mem={m2_st_mem['p50']}/{m2_st_mem['p95']} bz_jumps={non_lift_bz_jumps} low2obs={low2obs_frames}"
        + (f"  WARN: {'; '.join(m2_warns)}" if m2_warns else "")
    )
    print(
        f"  [3. SLOPE->WALL]        [{voxel_health['metric3_slope_as_wall']['status']}] "
        f"near={m3_near['p50']}/{m3_near['p95']} st_live_p95={m3_st_live['p95']} "
        f"slab_p50/p90/p95={m3_slab['p50']}/{m3_slab['p90']}/{m3_slab['p95']}(f>=35:{high_slab_frames}) "
        f"slp_p95={m3_slp['p95']} ovhL_p95={m3_ovhl['p95']}"
        + (f"  WARN: {'; '.join(m3_warns)}" if m3_warns else "")
    )

    map_audit = audit_slam_map(args.map_prefix) if args.map_prefix else {}

    if args.json_path and os.path.isfile(args.json_path):
        try:
            with open(args.json_path, encoding="utf-8") as f:
                data = json.load(f)
            data["stats"] = summary
            data["voxel_health"] = voxel_health
            if map_audit:
                data["map_audit"] = map_audit
            with open(args.json_path, "w", encoding="utf-8") as f:
                json.dump(data, f, indent=2)
        except Exception as exc:
            print(f"WARN updating json {args.json_path}: {exc}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
