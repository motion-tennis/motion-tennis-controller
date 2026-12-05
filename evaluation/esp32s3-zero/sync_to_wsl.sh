#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
#
# Copies the evaluation sources from the Windows checkout into the WSL west
# workspace, so they can be built on the Linux file system.
#
#   evaluation/esp32s3-zero/zero_blink  ->  ~/zephyrproject/apps/zero_blink
#   evaluation/esp32s3-zero/board       ->  ~/zephyrproject/hardware/esp32s3_zero  (--board)
#
# The source is the directory this script lives in, so call it via its Windows
# path, for example:
#   bash /mnt/d/.../motion-tennis-controller/evaluation/esp32s3-zero/sync_to_wsl.sh
#
# Files deleted in the source are deleted in the target as well. Never copied or
# deleted: build/, .git/, __pycache__/ and src/wifi_credentials.h in the target.

set -euo pipefail

usage() {
	cat <<USAGE
Usage: $(basename "$0") [options]

  --board            also copy the board definition
  --dry-run, -n      only show what would change
  --workspace DIR    west workspace (default: \$ZEPHYR_WORKSPACE or ~/zephyrproject)
  --help, -h         show this help
USAGE
}

SRC_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE="${ZEPHYR_WORKSPACE:-$HOME/zephyrproject}"
WITH_BOARD=0
DRY_RUN=0

while [[ $# -gt 0 ]]; do
	case "$1" in
	--board) WITH_BOARD=1 ;;
	-n | --dry-run) DRY_RUN=1 ;;
	--workspace)
		WORKSPACE="${2:?--workspace needs a directory}"
		shift
		;;
	-h | --help)
		usage
		exit 0
		;;
	*)
		echo "Unknown option: $1" >&2
		usage >&2
		exit 2
		;;
	esac
	shift
done

die() {
	echo "Error: $*" >&2
	exit 1
}

command -v rsync >/dev/null || die "rsync is missing: sudo apt install rsync"
[[ -d "$SRC_ROOT/zero_blink" ]] || die "zero_blink not found next to this script ($SRC_ROOT)"
[[ -d "$WORKSPACE/.west" ]] || die "$WORKSPACE is not a west workspace (no .west directory)"

RSYNC_OPTS=(-rlt --delete --itemize-changes --exclude=build/ --exclude=.git/ --exclude=__pycache__/)
((DRY_RUN)) && RSYNC_OPTS+=(--dry-run)

CHANGED_FILE="$(mktemp)"
trap 'rm -f "$CHANGED_FILE"' EXIT

# Copies one directory and lists the changed files.
sync_dir() {
	local src="$1" dst="$2"
	shift 2

	if [[ -L "$dst" ]]; then
		echo "Skip $dst: it is a symbolic link to $(readlink -f "$dst"); nothing to copy."
		return
	fi
	mkdir -p "$dst"
	echo "Sync $src"
	echo "  -> $dst"
	# Itemized lines: "<flags> <path>"; keep changed files and deletions only.
	rsync "${RSYNC_OPTS[@]}" "$@" "$src/" "$dst/" |
		awk '$1 ~ /^(>f|cd|\*deleting)/ { print "  " $0 }' | tee -a "$CHANGED_FILE"
}

APP_DST="$WORKSPACE/apps/zero_blink"

# The local Wi-Fi credentials are never overwritten or deleted.
sync_dir "$SRC_ROOT/zero_blink" "$APP_DST" --exclude=src/wifi_credentials.h

if ((WITH_BOARD)); then
	sync_dir "$SRC_ROOT/board" "$WORKSPACE/hardware/esp32s3_zero"
fi

# Wi-Fi credentials: keep the WSL copy; otherwise take the Windows copy or the template.
CRED="$APP_DST/src/wifi_credentials.h"
if [[ ! -L "$APP_DST" && ! -e "$CRED" ]] && ((!DRY_RUN)); then
	if [[ -f "$SRC_ROOT/zero_blink/src/wifi_credentials.h" ]]; then
		cp "$SRC_ROOT/zero_blink/src/wifi_credentials.h" "$CRED"
		echo "Copied wifi_credentials.h from the Windows checkout."
	else
		cp "$SRC_ROOT/zero_blink/src/wifi_credentials.h.example" "$CRED"
		echo "Created $CRED from the template: enter SSID and password before building."
	fi
fi

if [[ ! -s "$CHANGED_FILE" ]]; then
	echo "No changes."
elif grep -Eq 'CMakeLists\.txt|prj\.conf|\.overlay|/boards/|deleting|^  >f\+\+\+' "$CHANGED_FILE"; then
	# New, deleted or build-configuration files need a fresh CMake run.
	echo "Build configuration or file set changed: run a pristine build (west build -p ...)."
fi
((DRY_RUN)) && echo "Dry run: nothing was copied."
exit 0
