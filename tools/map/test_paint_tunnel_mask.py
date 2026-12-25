#!/usr/bin/env python3
"""Unit tests for auto tunnel mask pre-generation in paint_tunnel_mask.py."""

import sys
import unittest
from pathlib import Path

import numpy as np

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

import paint_tunnel_mask as ptm  # noqa: E402


class TestPaintTunnelMaskAuto(unittest.TestCase):
    def _make_grid_points(self, xs, ys, z, jitter=0.0):
        xx, yy = np.meshgrid(xs, ys)
        pts = np.column_stack([xx.ravel(), yy.ravel(), np.full(xx.size, z, dtype=np.float32)])
        if jitter > 0.0:
            pts[:, 2] += jitter
        return pts.astype(np.float32)

    def test_estimate_floor_z_uses_free_cells_lowest_peak(self):
        h, w, res = 80, 80, 0.05
        base = np.full((h, w), 254, dtype=np.uint8)
        # Mark a wall strip occupied (should be ignored by 2D-free filter)
        base[0:20, :] = 0

        # Ground at z = +0.02 m across free cells (fewer points than tall wall clutter!)
        floor_pts = self._make_grid_points(
            np.arange(0.5, 3.0, 0.10), np.arange(0.5, 2.5, 0.10), 0.02
        )
        # Huge wall clutter at z = +0.34 m over occupied cells (would hijack old histogram)
        wall_xs = np.arange(0.1, 3.9, 0.03)
        wall_ys = np.arange(3.1, 3.9, 0.03)
        wall_pts = np.vstack([
            self._make_grid_points(wall_xs, wall_ys, 0.34),
            self._make_grid_points(wall_xs, wall_ys, 0.34),
            self._make_grid_points(wall_xs, wall_ys, 0.34),
        ])
        xyz = np.vstack([floor_pts, wall_pts])

        floor_z = ptm.estimate_pcd_floor_z(xyz, base_arr=base, origin_x=0.0, origin_y=0.0, res=res)
        self.assertAlmostEqual(floor_z, 0.02, delta=0.03)

    def test_detects_hollow_tunnel_and_rejects_clutter_overhang_and_void(self):
        h, w, res = 80, 80, 0.05
        base = np.full((h, w), 254, dtype=np.uint8)

        pts = []
        # 1) Ground plane at z=0.0 m across the free arena
        pts.append(self._make_grid_points(np.arange(0.1, 3.9, 0.10), np.arange(0.1, 3.9, 0.10), 0.0))

        # 2) Real hollow tunnel centered at x in [1.0, 1.55], y in [1.0, 1.80]
        #    Flanking walls at y=0.90..0.95 and y=1.85..1.90 (height z=0.14 m)
        for wy in (0.90, 0.94, 1.86, 1.90):
            pts.append(self._make_grid_points(np.arange(0.95, 1.60, 0.03), [wy], 0.14))
            pts.append(self._make_grid_points(np.arange(0.95, 1.60, 0.03), [wy], 0.15))
        #    Mark flanking walls occupied in 2D map too
        gy_lo = int(np.floor(0.90 / res))
        gy_hi = int(np.floor(1.90 / res))
        gx_lo = int(np.floor(0.95 / res))
        gx_hi = int(np.floor(1.58 / res))
        base[(h - 1) - gy_lo, gx_lo:gx_hi + 1] = 0
        base[(h - 1) - gy_hi, gx_lo:gx_hi + 1] = 0
        #    Dense low overhead beam at z=0.28..0.30 m (>=2 pts/cell)
        pts.append(self._make_grid_points(np.arange(1.02, 1.54, 0.035), np.arange(1.02, 1.78, 0.035), 0.28))
        pts.append(self._make_grid_points(np.arange(1.02, 1.54, 0.035), np.arange(1.02, 1.78, 0.035), 0.30))

        # 3) Distractor A: open overhang with NO flanking walls (x in [2.4, 3.0], y in [1.0, 1.8])
        pts.append(self._make_grid_points(np.arange(2.40, 2.95, 0.035), np.arange(1.00, 1.75, 0.035), 0.28))
        pts.append(self._make_grid_points(np.arange(2.40, 2.95, 0.035), np.arange(1.00, 1.75, 0.035), 0.30))

        # 4) Distractor B: beam over UNKNOWN void (x in [2.4, 3.0], y in [2.6, 3.2])
        ux0, ux1 = int(2.35 / res), int(3.05 / res)
        uy0, uy1 = (h - 1) - int(3.25 / res), (h - 1) - int(2.55 / res)
        base[uy0:uy1 + 1, ux0:ux1 + 1] = 205
        pts.append(self._make_grid_points(np.arange(2.40, 2.95, 0.035), np.arange(2.60, 3.20, 0.035), 0.28))
        pts.append(self._make_grid_points(np.arange(2.40, 2.95, 0.035), np.arange(2.60, 3.20, 0.035), 0.30))

        # 5) Distractor C: dense clutter / pillar patch with walls right inside (x in [0.5, 1.1], y in [2.6, 3.2])
        pts.append(self._make_grid_points(np.arange(0.55, 1.05, 0.04), np.arange(2.65, 3.15, 0.04), 0.14))
        pts.append(self._make_grid_points(np.arange(0.55, 1.05, 0.04), np.arange(2.65, 3.15, 0.04), 0.15))
        pts.append(self._make_grid_points(np.arange(0.55, 1.05, 0.04), np.arange(2.65, 3.15, 0.04), 0.28))
        pts.append(self._make_grid_points(np.arange(0.55, 1.05, 0.04), np.arange(2.65, 3.15, 0.04), 0.30))

        xyz = np.vstack(pts)
        mask, stats = ptm.auto_generate_tunnel_mask(
            xyz, base, origin_x=0.0, origin_y=0.0, res=res, dilate_cells=0
        )
        self.assertEqual(stats["num_tunnels"], 1, f"unexpected tunnels: {stats}")
        self.assertGreater(stats["num_cells"], 80)

        # Ensure dilated mask stays strictly outside occupied walls & unknown void
        mask_d, stats_d = ptm.auto_generate_tunnel_mask(
            xyz, base, origin_x=0.0, origin_y=0.0, res=res, dilate_cells=1
        )
        self.assertEqual(stats_d["num_tunnels"], 1)
        self.assertGreater(stats_d["num_cells"], stats["num_cells"])
        self.assertFalse(np.any(mask_d & (base < 230)))
        self.assertTrue(np.all(mask <= mask_d))

    def test_auto_mask_detects_occupied_match1_tunnel_and_clears_base_map(self):
        import tempfile
        from PIL import Image

        h, w, res = 80, 80, 0.05
        base = np.full((h, w), 254, dtype=np.uint8)
        pts = [self._make_grid_points(np.arange(0.1, 3.9, 0.10), np.arange(0.1, 3.9, 0.10), 0.0)]

        # Real hollow tunnel x in [1.0, 1.55], y in [1.0, 1.80]
        for wy in (0.90, 0.94, 1.86, 1.90):
            pts.append(self._make_grid_points(np.arange(0.95, 1.60, 0.03), [wy], 0.14))
            pts.append(self._make_grid_points(np.arange(0.95, 1.60, 0.03), [wy], 0.15))
        gy_lo, gy_hi = int(np.floor(0.90 / res)), int(np.floor(1.90 / res))
        gx_lo, gx_hi = int(np.floor(0.95 / res)), int(np.floor(1.58 / res))
        base[(h - 1) - gy_lo, gx_lo:gx_hi + 1] = 0
        base[(h - 1) - gy_hi, gx_lo:gx_hi + 1] = 0

        # Simulate Match 1 (USE_TUNNEL_ALIGN=False): interior under beam marked occupied (0) / unknown (205)
        tx0, tx1 = int(np.floor(1.00 / res)), int(np.floor(1.55 / res))
        ty0, ty1 = (h - 1) - int(np.floor(1.80 / res)), (h - 1) - int(np.floor(1.00 / res))
        base[ty0:ty1 + 1, tx0:tx1 + 1] = 0
        base[ty0:ty0 + 3, tx0:tx1 + 1] = 205

        pts.append(self._make_grid_points(np.arange(1.02, 1.54, 0.035), np.arange(1.02, 1.78, 0.035), 0.28))
        pts.append(self._make_grid_points(np.arange(1.02, 1.54, 0.035), np.arange(1.02, 1.78, 0.035), 0.30))
        xyz = np.vstack(pts)

        mask, stats = ptm.auto_generate_tunnel_mask(xyz, base, origin_x=0.0, origin_y=0.0, res=res)
        self.assertEqual(stats["num_tunnels"], 1, f"unexpected tunnels: {stats}")
        self.assertGreater(stats["num_cells"], 80)

        with tempfile.TemporaryDirectory() as td:
            img_path = Path(td) / "game.pgm"
            yaml_path = Path(td) / "game.yaml"
            Image.fromarray(base, mode="L").save(img_path)
            yaml_path.write_text("image: game.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n", encoding="utf-8")
            mask_yaml_path = Path(td) / "game_tunnel_mask.yaml"
            _, _, backup_path, changed = ptm.save_tunnel_mask(
                yaml_path,
                {"resolution": res, "origin": [0.0, 0.0, 0.0]},
                img_path,
                base,
                mask,
                mask_yaml_path,
                clear_base_map_obstacles=True,
            )
            self.assertGreater(changed, 80)
            self.assertIsNotNone(backup_path)
            updated = np.array(Image.open(img_path).convert("L"), dtype=np.uint8)
            self.assertTrue(np.all(updated[mask] == 254))


if __name__ == "__main__":
    unittest.main()
