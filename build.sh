#!/bin/bash
# Build firmware locally with the official ZMK build container.
#
# Expected layout (siblings of this repo):
#   ../zmk                                        zmkfirmware/zmk (west init -l app && west update)
#   ../zmk-modules/zmk-pmw3610-driver             badjeff/zmk-pmw3610-driver
#   ../zmk-modules/zmk-input-processor-text-mode  charybdis text layer
#   ../zmk-modules/zmk-behavior-mouse-wiggler     charybdis wiggler combo
#
# Usage: ./build.sh [target...]   (default: all)
# Output: ./firmware/<target>.uf2, logs in ./firmware/logs/
# ZMK_LOGGING=1 ./build.sh ...   adds the zmk-usb-logging snippet
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
CONFIG_REPO="$(cd "$(dirname "$0")" && pwd)"
OUT="$CONFIG_REPO/firmware"
ENGINE="${CONTAINER_ENGINE:-$(command -v podman || command -v docker)}"
IMAGE="${ZMK_IMAGE:-docker.io/zmkfirmware/zmk-build-arm:4.1-branch}"
MODS=/workspaces/zmk-modules
JOBS="${JOBS:-$(nproc)}"
SNIPPET="${ZMK_LOGGING:+-S zmk-usb-logging}"

NANO="nice_nano//zmk"
XIAO="xiao_ble//zmk"

# name | board | shield | extra modules
TARGETS=(
  "charybdis_left|$NANO|charybdis_left|$MODS/zmk-input-processor-text-mode;$MODS/zmk-behavior-mouse-wiggler"
  "charybdis_right|$NANO|charybdis_right|$MODS/zmk-pmw3610-driver;$MODS/zmk-behavior-mouse-wiggler"
  "flkb|$NANO|flkb|"
  "flkb_dongle_central|xiao_ble|flkb_dongle_central|"
  "flkb_dongle_peripheral|$NANO|flkb_dongle_peripheral|"
  "flhp|$NANO|flhp|"
  "handpump|$NANO|handpump|"
  "lily58_left|$NANO|splitkb_aurora_lily58_left|"
  "lily58_right|$NANO|splitkb_aurora_lily58_right|"
  "cradio_left|$NANO|cradio_left|"
  "cradio_right|$NANO|cradio_right|"
  "skeletyl_left|$NANO|tbkmini_left|"
  "skeletyl_right|$NANO|tbkmini_right|"
  "gh|$NANO|gh|"
  "gh5|$XIAO|gh5|"
  "ghfb|$XIAO|ghfb|"
  "settings_reset|$NANO|settings_reset|"
)

run() {
  "$ENGINE" run --rm --security-opt label=disable \
    -v "$ROOT/zmk:/workspaces/zmk" \
    -v "$CONFIG_REPO:/workspaces/zmk-config" \
    -v "$ROOT/zmk-modules:/workspaces/zmk-modules" \
    "$IMAGE" bash -c "$1"
}

build_target() {
  local name=$1 board=$2 shield=$3 mods=$4
  echo "=== $name ($shield on $board)"
  if run "cd /workspaces/zmk/app && west build -o=-j$JOBS -p -d /tmp/build -b '$board' $SNIPPET -- \
        -DZMK_CONFIG=/workspaces/zmk-config/config -DSHIELD='$shield' \
        ${mods:+\"-DZMK_EXTRA_MODULES=$mods\"} \
      && cp /tmp/build/zephyr/zmk.uf2 /workspaces/zmk-config/firmware/$name.uf2" \
      >"$OUT/logs/$name.log" 2>&1; then
    echo "    ok"
  else
    echo "    FAILED (see firmware/logs/$name.log)"; FAILED+=("$name")
  fi
}

build_dongle() {
  local board="${DONGLE_BOARD:-xiao_ble}" target="${DONGLE_TARGET:-Charybdis}"
  echo "=== dongle ($board, pairs with \"$target\")"
  if run "cd /workspaces/zmk && west build -o=-j$JOBS -p -b '$board' \
        -s /workspaces/zmk-config/dongle -d /tmp/build -- \
        -DBOARD_ROOT=/workspaces/zmk/app/module -DDONGLE_TARGET_NAME='$target' \
      && cp /tmp/build/zephyr/zephyr.uf2 /workspaces/zmk-config/firmware/dongle.uf2" \
      >"$OUT/logs/dongle.log" 2>&1; then
    echo "    ok"
  else
    echo "    FAILED (see firmware/logs/dongle.log)"; FAILED+=("dongle")
  fi
}

usage() {
  echo "Usage: $0 [all|dongle|charybdis|<target>...]"
  echo "Targets:"; for t in "${TARGETS[@]}"; do echo "  ${t%%|*}"; done; echo "  dongle"
  echo "Env: DONGLE_BOARD (xiao_ble|nice_nano), DONGLE_TARGET (BLE name), CONTAINER_ENGINE, ZMK_IMAGE"
  exit 1
}

mkdir -p "$OUT/logs"
FAILED=()
[ $# -eq 0 ] && set -- all

for arg in "$@"; do
  # old target names
  case "$arg" in
    left) arg=charybdis_left ;; right) arg=charybdis_right ;; reset) arg=settings_reset ;;
    flkb-dongle) arg=flkb_dongle_central ;; flkb-peripheral) arg=flkb_dongle_peripheral ;;
  esac
  case "$arg" in
    -h|--help) usage ;;
    all) for t in "${TARGETS[@]}"; do IFS='|' read -r n b s m <<<"$t"; build_target "$n" "$b" "$s" "$m"; done; build_dongle ;;
    dongle) build_dongle ;;
    *)
      found=0
      # exact name first; otherwise a prefix like "charybdis" -> both halves
      for t in "${TARGETS[@]}"; do
        IFS='|' read -r n b s m <<<"$t"
        if [[ "$n" == "$arg" ]]; then build_target "$n" "$b" "$s" "$m"; found=1; fi
      done
      if [ $found -eq 0 ]; then
        for t in "${TARGETS[@]}"; do
          IFS='|' read -r n b s m <<<"$t"
          if [[ "$n" == "${arg}_"* ]]; then build_target "$n" "$b" "$s" "$m"; found=1; fi
        done
      fi
      [ $found -eq 1 ] || { echo "Unknown target: $arg"; usage; }
      ;;
  esac
done

echo; ls -lh "$OUT"/*.uf2 2>/dev/null || true
if [ ${#FAILED[@]} -gt 0 ]; then echo "Failed: ${FAILED[*]}"; exit 1; fi
