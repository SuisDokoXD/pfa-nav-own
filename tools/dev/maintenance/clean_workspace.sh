#!/usr/bin/env bash
set -euo pipefail

# Safely clean gitignored runtime/build/simulation junk in pfa-nav-own.
# Defaults to --dry-run (prints what would be deleted without removing anything).
#
# Usage:
#   bash tools/maintenance/clean_workspace.sh              # dry-run (default)
#   bash tools/maintenance/clean_workspace.sh --dry-run    # dry-run
#   bash tools/maintenance/clean_workspace.sh --apply      # execute cleanup
#   bash tools/maintenance/clean_workspace.sh --apply --keep-logs 3
#
# Safety guarantees:
#   - Never deletes Git-tracked files (verified via git ls-files).
#   - Never touches real-robot configs, maps, or PCDs (*_reality*, config/reality, map/reality, pcd/reality).
#   - Preserves simulation prior-map assets (map/simulation/game.*, pcd/simulation/game.pcd, scans.pcd).
#   - Preserves latest colcon log directories + latest* symlinks.
#   - Gracefully skips non-writable / root-owned files with a note.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"

APPLY=0
KEEP_LOGS=2

usage() {
  cat <<'EOF'
Usage: clean_workspace.sh [options]

Options:
  -n, --dry-run          Preview files/dirs to remove without deleting (default)
      --apply            Actually delete matched untracked/gitignored junk
      --keep-logs N      Number of newest colcon log/ directories to keep (default: 2)
  -h, --help             Show this help

Cleaned categories (all untracked/gitignored):
  1. src/pb2025_sentry_nav/point_lio/PCD/scans*.pcd
  2. src/pb2025_sentry_nav/pb2025_nav_bringup/map/simulation/auto_map_*
  3. build/sim_slam_install/*
  4. log/<old build/test dirs> (retaining newest N + latest* symlinks)
  5. **/__pycache__ and **/.pytest_cache (excluding .git)
  6. Empty directories inside runtime/sessions/
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -n|--dry-run)
      APPLY=0
      shift
      ;;
    --apply)
      APPLY=1
      shift
      ;;
    --keep-logs)
      KEEP_LOGS="${2:-2}"
      if ! [[ "$KEEP_LOGS" =~ ^[0-9]+$ ]]; then
        echo "ERROR: --keep-logs must be a non-negative integer (got '$KEEP_LOGS')" >&2
        exit 2
      fi
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "ERROR: Unknown argument: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

cd "$WS_ROOT"

IN_GIT=0
declare -A TRACKED_FILES=()
if git rev-parse --is-inside-work-tree >/dev/null 2>&1; then
  IN_GIT=1
  while IFS= read -r -d '' f; do
    TRACKED_FILES["$f"]=1
  done < <(git ls-files -z 2>/dev/null || true)
fi

human_bytes() {
  local b="$1"
  awk -v b="$b" 'BEGIN {
    if (b >= 1073741824) printf "%.2f GiB", b / 1073741824;
    else if (b >= 1048576) printf "%.2f MiB", b / 1048576;
    else if (b >= 1024) printf "%.1f KiB", b / 1024;
    else printf "%d B", b;
  }'
}

is_protected_path() {
  local rel="$1"
  case "$rel" in
    *config/reality/*|*map/reality/*|*pcd/reality/*|*_reality*)
      return 0
      ;;
    src/pb2025_sentry_nav/pb2025_nav_bringup/map/simulation/game.*)
      return 0
      ;;
    src/pb2025_sentry_nav/pb2025_nav_bringup/pcd/simulation/game.pcd|\
    src/pb2025_sentry_nav/pb2025_nav_bringup/pcd/simulation/scans.pcd)
      return 0
      ;;
  esac
  if [[ "$IN_GIT" -eq 1 ]]; then
    if [[ -d "$rel" ]]; then
      if [[ -n "$(git ls-files -- "$rel" 2>/dev/null | head -n 1)" ]]; then
        return 0
      fi
    else
      if [[ -n "${TRACKED_FILES[$rel]:-}" ]]; then
        return 0
      fi
    fi
  fi
  return 1
}

TOTAL_BYTES=0
TOTAL_ITEMS=0
SKIPPED_ITEMS=0

process_category() {
  local label="$1"
  shift
  local items=("$@")
  local cat_bytes=0
  local cat_count=0
  local cat_skipped=0

  for raw in "${items[@]}"; do
    [[ -z "$raw" ]] && continue
    local rel="${raw#./}"
    [[ ! -e "$rel" && ! -L "$rel" ]] && continue

    if is_protected_path "$rel"; then
      echo "  [SKIP-PROTECTED] $rel"
      cat_skipped=$((cat_skipped + 1))
      continue
    fi

    # Check writability on parent and self (skip root-owned files cleanly)
    local parent
    parent="$(dirname "$rel")"
    if [[ ! -w "$parent" ]] || { [[ -d "$rel" ]] && [[ ! -w "$rel" ]]; }; then
      echo "  [SKIP-PERM] $rel (insufficient write permission)"
      cat_skipped=$((cat_skipped + 1))
      continue
    fi

    local sz=0
    sz="$(du -sb -- "$rel" 2>/dev/null | awk '{print $1}' || echo 0)"
    sz="${sz:-0}"
    cat_bytes=$((cat_bytes + sz))
    cat_count=$((cat_count + 1))

    if [[ "$APPLY" -eq 1 ]]; then
      if ! rm -rf -- "$rel" 2>/dev/null; then
        echo "  [SKIP-ERR] failed to remove $rel"
        cat_skipped=$((cat_skipped + 1))
        cat_count=$((cat_count - 1))
        cat_bytes=$((cat_bytes - sz))
      fi
    fi
  done

  TOTAL_BYTES=$((TOTAL_BYTES + cat_bytes))
  TOTAL_ITEMS=$((TOTAL_ITEMS + cat_count))
  SKIPPED_ITEMS=$((SKIPPED_ITEMS + cat_skipped))
  printf "%-42s %6d items   %10s" "$label" "$cat_count" "$(human_bytes "$cat_bytes")"
  if [[ "$cat_skipped" -gt 0 ]]; then
    printf "  (skipped: %d)" "$cat_skipped"
  fi
  printf "\n"
}

if [[ "$APPLY" -eq 1 ]]; then
  echo "=== clean_workspace.sh [APPLY] root=$WS_ROOT ==="
else
  echo "=== clean_workspace.sh [DRY-RUN] root=$WS_ROOT (pass --apply to delete) ==="
fi

# 1. point_lio/PCD/scans*.pcd
mapfile -t pcd_items < <(find src/pb2025_sentry_nav/point_lio/PCD -maxdepth 1 -type f -name 'scans*.pcd' 2>/dev/null | sort || true)
process_category "1. point_lio/PCD/scans*.pcd" "${pcd_items[@]}"

# 2. map/simulation/auto_map_*
mapfile -t automap_items < <(find src/pb2025_sentry_nav/pb2025_nav_bringup/map/simulation -maxdepth 1 -type f -name 'auto_map_*' 2>/dev/null | sort || true)
process_category "2. map/simulation/auto_map_*" "${automap_items[@]}"

# 3. build/sim_slam_install/*
mapfile -t slam_inst_items < <(find build/sim_slam_install -mindepth 1 -maxdepth 1 2>/dev/null | sort || true)
process_category "3. build/sim_slam_install/*" "${slam_inst_items[@]}"

# 4. Old colcon log/ directories (keep newest KEEP_LOGS + symlink targets of latest*)
log_items=()
if [[ -d log ]]; then
  declare -A keep_log_map=()
  for sym in log/latest log/latest_build log/latest_test log/latest_list; do
    if [[ -L "$sym" ]]; then
      target="$(readlink -f -- "$sym" 2>/dev/null || true)"
      if [[ -n "$target" ]]; then
        keep_log_map["$(basename "$target")"]=1
      fi
    fi
  done
  mapfile -t all_log_dirs < <(find log -mindepth 1 -maxdepth 1 -type d -printf '%T@ %p\n' 2>/dev/null | sort -rn | awk '{print $2}' || true)
  kept=0
  for d in "${all_log_dirs[@]}"; do
    base="$(basename "$d")"
    if [[ "$kept" -lt "$KEEP_LOGS" ]]; then
      kept=$((kept + 1))
      continue
    fi
    if [[ -n "${keep_log_map[$base]:-}" ]]; then
      continue
    fi
    log_items+=("$d")
  done
fi
process_category "4. old log/ dirs (keep >=$KEEP_LOGS + latest*)" "${log_items[@]}"

# 5. __pycache__ and .pytest_cache (skip .git, build, install)
mapfile -t pycache_items < <(find . \( -path './.git' -o -path './build' -o -path './install' \) -prune -o -type d \( -name '__pycache__' -o -name '.pytest_cache' \) -print 2>/dev/null | sort || true)
process_category "5. __pycache__ & .pytest_cache" "${pycache_items[@]}"

# 6. Empty dirs under runtime/sessions
mapfile -t empty_sess_items < <(find runtime/sessions -mindepth 1 -type d -empty 2>/dev/null | sort -r || true)
process_category "6. empty runtime/sessions/*" "${empty_sess_items[@]}"

echo "------------------------------------------------------------------------"
if [[ "$APPLY" -eq 1 ]]; then
  printf "TOTAL REMOVED: %d items, %s reclaimed (skipped: %d)\n" "$TOTAL_ITEMS" "$(human_bytes "$TOTAL_BYTES")" "$SKIPPED_ITEMS"
else
  printf "TOTAL CANDIDATES: %d items, %s reclaimable (skipped: %d)\n" "$TOTAL_ITEMS" "$(human_bytes "$TOTAL_BYTES")" "$SKIPPED_ITEMS"
fi

# Note known root-owned artifact if present (never attempt sudo)
if [[ -e "src/small_gicp/build/install_manifest.txt" && ! -w "src/small_gicp/build/install_manifest.txt" ]]; then
  echo "NOTE: Skipped non-writable root-owned file: src/small_gicp/build/install_manifest.txt (remove manually with sudo if undesired)."
fi
