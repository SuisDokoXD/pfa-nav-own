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
import math
import os
import shutil
import sys
import time
from pathlib import Path

import numpy as np
import yaml
from PIL import Image


def _pil_to_u8(img: Image.Image) -> np.ndarray:
    """Convert a PIL image to an owned uint8 grayscale array without NumPy 2.0 deprecation."""
    gray = img.convert("L")
    return np.frombuffer(gray.tobytes(), dtype=np.uint8).reshape((gray.height, gray.width)).copy()


def bresenham_cells(x0: int, y0: int, x1: int, y1: int):
    """Return inclusive integer (x, y) cells along the segment from (x0, y0) to (x1, y1)."""
    cells = []
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    x, y = x0, y0
    while True:
        cells.append((x, y))
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy
    return cells


def snap_line_endpoint(p0, p1):
    """Snap p1 relative to p0 onto the nearest 45-degree increment (0/45/90/...)."""
    x0, y0 = p0
    x1, y1 = p1
    dx = x1 - x0
    dy = y1 - y0
    if dx == 0 and dy == 0:
        return (x0, y0)
    angle = math.atan2(dy, dx)
    snapped = round(angle / (math.pi / 4.0)) * (math.pi / 4.0)
    sector = int(round(snapped / (math.pi / 4.0))) % 8
    if sector in (0, 4):
        return (x1, y0)
    if sector in (2, 6):
        return (x0, y1)
    d = int(round((abs(dx) + abs(dy)) * 0.5))
    sx = 1 if dx >= 0 else -1
    sy = 1 if dy >= 0 else -1
    return (x0 + sx * d, y0 + sy * d)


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
    with Image.open(img_path) as img:
        arr = _pil_to_u8(img)
    return meta, img_path, arr


def default_mask_yaml_path(map_yaml_path: Path) -> Path:
    map_yaml_path = Path(map_yaml_path).resolve()
    return map_yaml_path.parent / f"{map_yaml_path.stem}_tunnel_mask.yaml"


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
        f.write("free_thresh: 0.25\n")

    backup_path = None
    changed_pixels = 0
    updated = base_arr.copy()
    if clear_base_map_obstacles and np.any(mask):
        # Only turn occupied/unknown pixels inside painted tunnel cells to free white (254)
        to_clear = mask & (updated < 230)
        updated[to_clear] = np.uint8(254)

    if write_base_map or (clear_base_map_obstacles and np.any(mask)):
        with Image.open(base_img_path) as img:
            on_disk = _pil_to_u8(img)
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

    def __init__(self, root, map_yaml_path: Path, mask_yaml_path: Path):
        import tkinter as tk
        from tkinter import messagebox, ttk

        self.tk = tk
        self.ttk = ttk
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
        self.tool_mode = tk.StringVar(value="brush")  # brush | line | rect
        self.show_grid = tk.BooleanVar(value=True)
        self.clear_obstacles_var = tk.BooleanVar(value=False)

        self._pan_start = None
        self._drag_start = None
        self._drag_end = None
        self._drag_button = None
        self._preview_ids = []
        self._tk_img = None
        self._stroke_snapshot_saved = False

        self.root.title(f"离线地图修图与隧道栅格标注工具 - {self.map_yaml_path.name}")
        self.root.geometry("1240x840")
        self._build_ui()
        self._bind_events()
        self._render()

    def _build_ui(self):
        tk, ttk = self.tk, self.ttk

        bar = ttk.Frame(self.root, padding=6)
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

        tool_frame = ttk.LabelFrame(bar, text="绘制工具 [B/L/R]", padding=(6, 2))
        tool_frame.pack(side=tk.LEFT, padx=(0, 8))
        ttk.Radiobutton(
            tool_frame, text="B:画笔", value="brush", variable=self.tool_mode,
            command=lambda: (self._cancel_drag(), self._update_mode_hint())
        ).pack(side=tk.LEFT, padx=3)
        ttk.Radiobutton(
            tool_frame, text="L:直线", value="line", variable=self.tool_mode,
            command=lambda: (self._cancel_drag(), self._update_mode_hint())
        ).pack(side=tk.LEFT, padx=3)
        ttk.Radiobutton(
            tool_frame, text="R:矩形", value="rect", variable=self.tool_mode,
            command=lambda: (self._cancel_drag(), self._update_mode_hint())
        ).pack(side=tk.LEFT, padx=3)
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
        tool_labels = {"brush": "B:画笔", "line": "L:直线", "rect": "R:矩形"}
        tool_lbl = tool_labels.get(self.tool_mode.get(), "B:画笔")
        self.help_var.set(
            f"{action} | 工具[{tool_lbl}]  ||  B/L/R=画笔/直线/矩形 | 直线按住Ctrl吸附水平/竖直/45° | "
            "Esc=取消拖拽 | 滚轮/+/-=缩放 | 中键/Shift+左键=平移 | [/]=画笔大小 | Ctrl+Z=撤销"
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

        self.root.bind("<Control-s>", lambda _e: self.save())
        self.root.bind("<Control-z>", lambda _e: self.undo())
        self.root.bind("1", lambda _e: (self.edit_mode.set("tunnel"), self._update_mode_hint()))
        self.root.bind("2", lambda _e: (self.edit_mode.set("base_erase"), self._update_mode_hint()))
        self.root.bind("3", lambda _e: (self.edit_mode.set("base_wall"), self._update_mode_hint()))
        self.root.bind("b", lambda _e: self._select_tool("brush"))
        self.root.bind("B", lambda _e: self._select_tool("brush"))
        self.root.bind("l", lambda _e: self._toggle_tool("line"))
        self.root.bind("L", lambda _e: self._toggle_tool("line"))
        self.root.bind("r", lambda _e: self._toggle_tool("rect"))
        self.root.bind("R", lambda _e: self._toggle_tool("rect"))
        self.root.bind("<Escape>", lambda _e: self._cancel_drag())
        self.root.bind("g", lambda _e: (self.show_grid.set(not self.show_grid.get()), self._render()))
        self.root.bind("0", lambda _e: self.reset_view())
        self.root.bind("+", lambda _e: self._zoom_center(1.25))
        self.root.bind("=", lambda _e: self._zoom_center(1.25))
        self.root.bind("-", lambda _e: self._zoom_center(0.8))
        self.root.bind("[", lambda _e: self.brush_radius.set(max(0, self.brush_radius.get() - 1)))
        self.root.bind("]", lambda _e: self.brush_radius.set(min(12, self.brush_radius.get() + 1)))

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

    def _select_tool(self, target: str):
        self.tool_mode.set(target)
        self._cancel_drag()
        self._update_mode_hint()

    def _toggle_tool(self, target: str):
        next_tool = "brush" if self.tool_mode.get() == target else target
        self._select_tool(next_tool)

    def _paint_line(self, p0, p1, primary: bool):
        r = max(0, int(self.brush_radius.get()))
        for cx, cy in bresenham_cells(p0[0], p0[1], p1[0], p1[1]):
            self._apply_region(cx - r, cx + r, cy - r, cy + r, primary)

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

    def _resolve_drag_end(self, event, start):
        ix, iy = self._canvas_to_img(event.x, event.y)
        snap = bool(event.state & 0x0004)
        if self.tool_mode.get() == "line" and snap:
            return snap_line_endpoint(start, (ix, iy)), True
        return (ix, iy), False

    def _on_left_press(self, event):
        if event.state & 0x0001:  # Shift held -> pan
            return
        self.canvas.focus_set()
        ix, iy = self._canvas_to_img(event.x, event.y)
        tool = self.tool_mode.get()
        if tool == "brush":
            self._push_undo()
            self._stroke_snapshot_saved = True
            self._paint_disc(ix, iy, True)
            self._render()
        else:
            self._drag_start = (ix, iy)
            self._drag_end = (ix, iy)
            self._drag_button = "left"
            if tool == "line":
                self._draw_line_preview(self._drag_start, self._drag_end, self._rect_color(True))
                self._update_status(ix, iy, line_start=self._drag_start, snapped=False)
            else:
                self._draw_rect_preview(self._drag_start, self._drag_end, self._rect_color(True))
                self._update_status(ix, iy)

    def _on_left_drag(self, event):
        if event.state & 0x0001:
            return
        tool = self.tool_mode.get()
        if tool == "brush":
            ix, iy = self._canvas_to_img(event.x, event.y)
            self._update_status(ix, iy)
            self._paint_disc(ix, iy, True)
            self._render()
        elif self._drag_start is not None and self._drag_button == "left":
            end, snapped = self._resolve_drag_end(event, self._drag_start)
            self._drag_end = end
            if tool == "line":
                self._draw_line_preview(self._drag_start, end, self._rect_color(True))
                self._update_status(end[0], end[1], line_start=self._drag_start, snapped=snapped)
            else:
                self._draw_rect_preview(self._drag_start, end, self._rect_color(True))
                self._update_status(end[0], end[1])

    def _on_left_release(self, event):
        tool = self.tool_mode.get()
        if tool in ("line", "rect") and self._drag_start is not None and self._drag_button == "left":
            end, _ = self._resolve_drag_end(event, self._drag_start)
            start = self._drag_start
            self._push_undo()
            if tool == "line":
                self._paint_line(start, end, True)
            else:
                self._paint_rect(start, end, True)
            self._drag_start = None
            self._drag_end = None
            self._drag_button = None
            self._clear_preview()
            self._render()
        self._stroke_snapshot_saved = False

    def _on_right_press(self, event):
        self.canvas.focus_set()
        ix, iy = self._canvas_to_img(event.x, event.y)
        tool = self.tool_mode.get()
        if tool == "brush":
            self._push_undo()
            self._stroke_snapshot_saved = True
            self._paint_disc(ix, iy, False)
            self._render()
        else:
            self._drag_start = (ix, iy)
            self._drag_end = (ix, iy)
            self._drag_button = "right"
            if tool == "line":
                self._draw_line_preview(self._drag_start, self._drag_end, self._rect_color(False))
                self._update_status(ix, iy, line_start=self._drag_start, snapped=False)
            else:
                self._draw_rect_preview(self._drag_start, self._drag_end, self._rect_color(False))
                self._update_status(ix, iy)

    def _on_right_drag(self, event):
        tool = self.tool_mode.get()
        if tool == "brush":
            ix, iy = self._canvas_to_img(event.x, event.y)
            self._update_status(ix, iy)
            self._paint_disc(ix, iy, False)
            self._render()
        elif self._drag_start is not None and self._drag_button == "right":
            end, snapped = self._resolve_drag_end(event, self._drag_start)
            self._drag_end = end
            if tool == "line":
                self._draw_line_preview(self._drag_start, end, self._rect_color(False))
                self._update_status(end[0], end[1], line_start=self._drag_start, snapped=snapped)
            else:
                self._draw_rect_preview(self._drag_start, end, self._rect_color(False))
                self._update_status(end[0], end[1])

    def _on_right_release(self, event):
        tool = self.tool_mode.get()
        if tool in ("line", "rect") and self._drag_start is not None and self._drag_button == "right":
            end, _ = self._resolve_drag_end(event, self._drag_start)
            start = self._drag_start
            self._push_undo()
            if tool == "line":
                self._paint_line(start, end, False)
            else:
                self._paint_rect(start, end, False)
            self._drag_start = None
            self._drag_end = None
            self._drag_button = None
            self._clear_preview()
            self._render()
        self._stroke_snapshot_saved = False

    def _draw_line_preview(self, p0, p1, color: str):
        self._clear_preview()
        cx0 = self.offset_x + (p0[0] + 0.5) * self.zoom
        cy0 = self.offset_y + (p0[1] + 0.5) * self.zoom
        cx1 = self.offset_x + (p1[0] + 0.5) * self.zoom
        cy1 = self.offset_y + (p1[1] + 0.5) * self.zoom
        r = max(0, int(self.brush_radius.get()))
        half_w = (r + 0.5) * self.zoom
        dx = cx1 - cx0
        dy = cy1 - cy0
        seg_len = math.hypot(dx, dy)
        if seg_len > 1e-6:
            nx = -dy / seg_len * half_w
            ny = dx / seg_len * half_w
            self._preview_ids.append(
                self.canvas.create_line(
                    cx0 + nx, cy0 + ny, cx1 + nx, cy1 + ny, fill=color, width=1, dash=(3, 3)
                )
            )
            self._preview_ids.append(
                self.canvas.create_line(
                    cx0 - nx, cy0 - ny, cx1 - nx, cy1 - ny, fill=color, width=1, dash=(3, 3)
                )
            )
            self._preview_ids.append(
                self.canvas.create_line(cx0, cy0, cx1, cy1, fill=color, width=2, dash=(6, 3))
            )
        else:
            self._preview_ids.append(
                self.canvas.create_rectangle(
                    cx0 - half_w,
                    cy0 - half_w,
                    cx0 + half_w,
                    cy0 + half_w,
                    outline=color,
                    width=2,
                    dash=(4, 2),
                )
            )
        dot_r = 4.0
        for px, py in ((cx0, cy0), (cx1, cy1)):
            self._preview_ids.append(
                self.canvas.create_oval(
                    px - dot_r, py - dot_r, px + dot_r, py + dot_r, fill=color, outline="#ffffff"
                )
            )

    def _draw_rect_preview(self, p0, p1, color: str):
        self._clear_preview()
        x0, x1 = sorted((p0[0], p1[0]))
        y0, y1 = sorted((p0[1], p1[1]))
        cx0 = self.offset_x + x0 * self.zoom
        cy0 = self.offset_y + y0 * self.zoom
        cx1 = self.offset_x + (x1 + 1) * self.zoom
        cy1 = self.offset_y + (y1 + 1) * self.zoom
        self._preview_ids.append(
            self.canvas.create_rectangle(cx0, cy0, cx1, cy1, outline=color, width=2, dash=(4, 2))
        )

    def _clear_preview(self):
        for item_id in self._preview_ids:
            self.canvas.delete(item_id)
        self._preview_ids = []

    def _cancel_drag(self):
        self._drag_start = None
        self._drag_end = None
        self._drag_button = None
        self._clear_preview()
        if hasattr(self, "status_var"):
            self._update_status(-1, -1)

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

    def _update_status(self, ix: int, iy: int, line_start=None, snapped: bool = False):
        painted = int(np.count_nonzero(self.mask))
        base_tag = "底图将改动(会变map_id)" if self._base_will_change() else "底图未改(map_id不变)"
        line_info = ""
        if line_start is not None:
            dx_cells = ix - line_start[0]
            dy_map = -(iy - line_start[1])
            len_m = math.hypot(dx_cells, dy_map) * self.res
            angle_deg = math.degrees(math.atan2(dy_map, dx_cells)) if (dx_cells or dy_map) else 0.0
            width_cells = 2 * max(0, int(self.brush_radius.get())) + 1
            width_cm = width_cells * self.res * 100.0
            snap_tag = " [Ctrl吸附]" if snapped else ""
            line_info = (
                f" | 直线: {len_m:.2f}m ({angle_deg:+.1f}°) 宽={width_cells}格/{width_cm:.0f}cm{snap_tag}"
            )
        if 0 <= ix < self.w and 0 <= iy < self.h:
            gy = self.h - 1 - iy
            mx = self.origin_x + (ix + 0.5) * self.res
            my = self.origin_y + (gy + 0.5) * self.res
            in_mask = " [隧道]" if self.mask[iy, ix] else ""
            self.status_var.set(
                f"地图: {self.w}x{self.h} (res={self.res:.3f}m) | "
                f"格子: ({ix}, {gy}) | map坐标: ({mx:+.2f}, {my:+.2f})m{in_mask}{line_info} | "
                f"隧道格: {painted} | {base_tag} | 缩放: {self.zoom:.1f}x"
            )
        else:
            self.status_var.set(
                f"地图: {self.w}x{self.h} (res={self.res:.3f}m){line_info} | "
                f"隧道格: {painted} | {base_tag} | 缩放: {self.zoom:.1f}x"
            )

    def _compose_rgb(self) -> np.ndarray:
        rgb = np.stack([self.base_arr, self.base_arr, self.base_arr], axis=-1).astype(np.float32)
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
        self._preview_ids = []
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
    args = parser.parse_args()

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
    TunnelMaskPainterApp(root, map_path, mask_path)
    root.mainloop()


if __name__ == "__main__":
    main()
