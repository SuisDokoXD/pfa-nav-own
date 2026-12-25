#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BRINGUP_DIR="$SCRIPT_DIR/src/pb2025_sentry_nav/pb2025_nav_bringup"
POINT_LIO_PCD_DIR="$SCRIPT_DIR/src/pb2025_sentry_nav/point_lio/PCD"
REALITY_MAP_DIR="$BRINGUP_DIR/map/reality"
REALITY_PCD_DIR="$BRINGUP_DIR/pcd/reality"
BACKUP_DIR="${PFA_BACKUP_DIR:-${HOME:-/home/pfa}/.cache/pfa-nav-backups}"
SESSION_ID="$(date +%Y%m%d_%H%M%S)"

WORLD=""
MAP_NAME=""
MAP_INPUT_DIR="$PWD"
PCD_FILE=""
ACTION="move"
FORCE=false
KEEP_TUNNEL_MASK=false

usage() {
    cat <<EOF
Usage: $(basename "$0") <world> [options]

Prepare real-robot SLAM output for slam:=False navigation.

Options:
  -m, --map-name NAME   Saved map basename, without .yaml/.pgm. Defaults to <world>.
      --map-dir DIR     Directory containing the saved .yaml/.pgm. Defaults to current dir.
      --pcd FILE        PCD file to install. Defaults to point_lio/PCD/scans.pcd or scan.pcd.
      --copy              Copy files instead of moving them.
      --force             Overwrite existing target files.
      --keep-tunnel-mask  Keep existing <world>_tunnel_mask.{yaml,pgm} instead of backing it up.
  -h, --help              Show this help.

Examples:
  $(basename "$0") game
  $(basename "$0") game --map-name my_saved_map
  $(basename "$0") game --map-dir /tmp/maps --pcd src/pb2025_sentry_nav/point_lio/PCD/scans.pcd
EOF
}

die() {
    echo "Error: $*" >&2
    exit 1
}

log() {
    echo "[prepare_reality_map] $*"
}

real_path() {
    realpath -m "$1"
}

validate_name() {
    local label="$1"
    local value="$2"

    [[ "$value" =~ ^[A-Za-z0-9._-]+$ ]] || die "$label can only contain letters, numbers, dot, underscore, and dash: $value"
    [[ "$value" != "." && "$value" != ".." ]] || die "$label cannot be '.' or '..'"
}

resolve_pcd_file() {
    if [[ -n "$PCD_FILE" ]]; then
        echo "$PCD_FILE"
        return
    fi

    # Prefer closed-loop scans_isam2.pcd when non-empty and within 10s of (or newer than)
    # the newest non-open-loop PCD; exclude *open_loop*.pcd from the mtime fallback.
    local latest_pcd=""
    local latest_ts=0
    if [[ -d "$POINT_LIO_PCD_DIR" ]]; then
        local latest_line
        latest_line="$(find "$POINT_LIO_PCD_DIR" -maxdepth 1 -type f -name '*.pcd' ! -name '*open_loop*.pcd' -size +0c -printf '%T@ %p\n' 2>/dev/null \
            | sort -nr | head -n 1)"
        if [[ -n "$latest_line" ]]; then
            latest_ts="${latest_line%% *}"
            latest_ts="${latest_ts%%.*}"
            latest_pcd="${latest_line#* }"
        fi
        local isam2_pcd="$POINT_LIO_PCD_DIR/scans_isam2.pcd"
        if [[ -f "$isam2_pcd" && -s "$isam2_pcd" ]]; then
            local isam2_ts
            isam2_ts="$(stat -c %Y "$isam2_pcd" 2>/dev/null || echo 0)"
            if [[ "$isam2_ts" -ge $((latest_ts - 10)) ]]; then
                echo "$isam2_pcd"
                return
            fi
        fi
    fi
    if [[ -n "$latest_pcd" && -f "$latest_pcd" ]]; then
        echo "$latest_pcd"
        return
    fi

    local candidates=(
        "$PWD/scans.pcd"
        "$PWD/scan.pcd"
    )

    local candidate
    for candidate in "${candidates[@]}"; do
        if [[ -f "$candidate" && -s "$candidate" ]]; then
            echo "$candidate"
            return
        fi
    done

    die "No PCD file found. Pass --pcd /path/to/scans.pcd"
}

place_file() {
    local src="$1"
    local dst="$2"

    [[ -f "$src" ]] || die "source file not found: $src"
    mkdir -p "$(dirname "$dst")"

    local src_real
    local dst_real
    src_real="$(real_path "$src")"
    dst_real="$(real_path "$dst")"

    if [[ "$src_real" == "$dst_real" ]]; then
        log "Already in place: $dst"
        return
    fi

    if [[ -e "$dst" && "$FORCE" != true ]]; then
        die "target already exists: $dst (use --force to overwrite)"
    fi

    if [[ "$FORCE" == true ]]; then
        rm -f "$dst"
    fi

    if [[ "$ACTION" == "copy" ]]; then
        cp "$src" "$dst"
        log "Copied $src -> $dst"
    else
        mv "$src" "$dst"
        log "Moved $src -> $dst"
    fi
}

rewrite_yaml_image() {
    local yaml_file="$1"
    local image_file="$2"

    command -v python3 >/dev/null 2>&1 || die "python3 is required to update the YAML image field"

    python3 - "$yaml_file" "$image_file" <<'PY'
import re
import sys
from pathlib import Path

yaml_path = Path(sys.argv[1])
image_name = sys.argv[2]

lines = yaml_path.read_text(encoding="utf-8").splitlines(keepends=True)
pattern = re.compile(r"^(\s*)image\s*:")
free_thresh_pattern = re.compile(r"^(\s*)free_thresh\s*:\s*([0-9.eE+-]+)")
updated = False
clamped_free_thresh = None

for i, line in enumerate(lines):
    match = pattern.match(line)
    if match:
        newline = "\n" if line.endswith("\n") else ""
        lines[i] = f"{match.group(1)}image: {image_name}{newline}"
        updated = True
        continue
    ft_match = free_thresh_pattern.match(line)
    if ft_match:
        try:
            old_ft = float(ft_match.group(2))
        except ValueError:
            old_ft = None
        if old_ft is not None and old_ft > 0.196:
            newline = "\n" if line.endswith("\n") else ""
            lines[i] = f"{ft_match.group(1)}free_thresh: 0.196{newline}"
            clamped_free_thresh = old_ft

if not updated:
    if lines and not lines[-1].endswith("\n"):
        lines[-1] += "\n"
    lines.append(f"image: {image_name}\n")

yaml_path.write_text("".join(lines), encoding="utf-8")
if clamped_free_thresh is not None:
    print(f"[prepare_reality_map] Normalized free_thresh: {clamped_free_thresh:g} -> 0.196 in {yaml_path}")
PY

    log "Updated YAML image field: $yaml_file -> $image_file"
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        -m|--map-name)
            [[ $# -ge 2 ]] || die "$1 requires a value"
            MAP_NAME="$2"
            shift 2
            ;;
        --map-dir)
            [[ $# -ge 2 ]] || die "$1 requires a value"
            MAP_INPUT_DIR="$2"
            shift 2
            ;;
        --pcd)
            [[ $# -ge 2 ]] || die "$1 requires a value"
            PCD_FILE="$2"
            shift 2
            ;;
        --copy)
            ACTION="copy"
            shift
            ;;
        --force)
            FORCE=true
            shift
            ;;
        --keep-tunnel-mask)
            KEEP_TUNNEL_MASK=true
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        -*)
            die "unknown option: $1"
            ;;
        *)
            [[ -z "$WORLD" ]] || die "only one world name is allowed"
            WORLD="$1"
            shift
            ;;
    esac
done

[[ -n "$WORLD" ]] || { usage; exit 1; }
validate_name "world" "$WORLD"

if [[ -z "$MAP_NAME" ]]; then
    MAP_NAME="$WORLD"
fi
validate_name "map name" "$MAP_NAME"

MAP_YAML="$MAP_INPUT_DIR/$MAP_NAME.yaml"
MAP_PGM="$MAP_INPUT_DIR/$MAP_NAME.pgm"
PCD_SOURCE="$(resolve_pcd_file)"

# Warn loudly if the 2D map YAML and 3D PCD timestamps differ by >10 minutes (catches stale PCD mix-ups!).
if [[ -f "$MAP_YAML" && -f "$PCD_SOURCE" ]]; then
    map_mtime="$(stat -c %Y "$MAP_YAML" 2>/dev/null || echo 0)"
    pcd_mtime="$(stat -c %Y "$PCD_SOURCE" 2>/dev/null || echo 0)"
    diff_sec=$(( map_mtime > pcd_mtime ? map_mtime - pcd_mtime : pcd_mtime - map_mtime ))
    if (( diff_sec > 600 )); then
        log "WARNING: Timestamp gap between $MAP_YAML and $PCD_SOURCE is $((diff_sec / 60)) min! Verify both came from the SAME SLAM session." >&2
    fi
fi

DEST_YAML="$REALITY_MAP_DIR/$WORLD.yaml"
DEST_PGM="$REALITY_MAP_DIR/$WORLD.pgm"
DEST_PCD="$REALITY_PCD_DIR/$WORLD.pcd"

# Check the complete set before moving or overwriting any member. In particular,
# do not replace a valid grid map and only then discover a missing scans.pcd.
SOURCES=("$MAP_YAML" "$MAP_PGM" "$PCD_SOURCE")
TARGETS=("$DEST_YAML" "$DEST_PGM" "$DEST_PCD")
command -v python3 >/dev/null 2>&1 || die "python3 is required to update the YAML image field"
for i in "${!SOURCES[@]}"; do
    [[ -s "${SOURCES[$i]}" && -f "${SOURCES[$i]}" ]] || die "source file missing or empty: ${SOURCES[$i]}"
    if [[ "$(real_path "${SOURCES[$i]}")" != "$(real_path "${TARGETS[$i]}")" ]]; then
        [[ ! -d "${TARGETS[$i]}" ]] || die "target is a directory: ${TARGETS[$i]}"
        if [[ -e "${TARGETS[$i]}" && "$FORCE" != true ]]; then
            die "target already exists: ${TARGETS[$i]} (use --force to overwrite)"
        fi
    fi
done

MAP_REPLACED=false
if [[ "$(real_path "$MAP_YAML")" != "$(real_path "$DEST_YAML")" ]] || \
   [[ "$(real_path "$MAP_PGM")" != "$(real_path "$DEST_PGM")" ]]; then
    MAP_REPLACED=true
fi

place_file "$MAP_YAML" "$DEST_YAML"
place_file "$MAP_PGM" "$DEST_PGM"
place_file "$PCD_SOURCE" "$DEST_PCD"
rewrite_yaml_image "$DEST_YAML" "$WORLD.pgm"

# When the 2D grid map is replaced, move any stale <world>_tunnel_mask.{yaml,pgm}
# into BACKUP_DIR (matching sim_slam_install_map.sh) to prevent misaligned mask reuse.
STALE_MASK_YAML="$REALITY_MAP_DIR/${WORLD}_tunnel_mask.yaml"
STALE_MASK_PGM="$REALITY_MAP_DIR/${WORLD}_tunnel_mask.pgm"
if [[ "$MAP_REPLACED" == true && "$KEEP_TUNNEL_MASK" != true ]] && \
   [[ -e "$STALE_MASK_YAML" || -e "$STALE_MASK_PGM" ]]; then
    mkdir -p "$BACKUP_DIR"
    for mask_path in "$STALE_MASK_YAML" "$STALE_MASK_PGM"; do
        if [[ -e "$mask_path" ]]; then
            backup_path="$BACKUP_DIR/$(basename -- "$mask_path").bak_${SESSION_ID}"
            mv "$mask_path" "$backup_path"
            log "Backed up stale tunnel mask: $mask_path -> $backup_path"
        fi
    done
    log "Moved stale tunnel mask for '$WORLD' to $BACKUP_DIR to prevent misalignment with the new map."
    log "Re-paint tunnel zones on the new map with: python3 tools/map/paint_tunnel_mask.py --map $DEST_YAML"
fi

cat <<EOF

Done.

Reality navigation can now be started with:
  ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py world:=$WORLD slam:=False use_robot_state_pub:=True
  # For new_sentry_robot (dual-Mid360 lifting sentry):
  WORLD=$WORLD bash tools/match_start/reality/nav_new_sentry.sh

Optional offline map edit & tunnel mask before waypoint annotation:
  python3 tools/map/paint_tunnel_mask.py --map $DEST_YAML
  tools/map/annotate_map.sh --map $DEST_YAML --rviz

No colcon build is required after this map/pcd move because the launch file reads these source-tree paths directly.
EOF
