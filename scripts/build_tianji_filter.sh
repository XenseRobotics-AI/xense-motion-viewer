#!/bin/sh
# Build the SDK command filter against the same RoboGuard core as the viewer.
set -eu
if [ "$#" -ne 3 ]; then
    echo "Usage: sh scripts/build_tianji_filter.sh LEROBOT_XENSEHAND XENSE_ROBOGUARD LIBPYTIANJI" >&2
    exit 2
fi
: "${XMV_WHEEL_DIR:?Set XMV_WHEEL_DIR to a wheel directory outside the checkout}"
stage=$(mktemp -d)
trap 'rm -rf "$stage"' EXIT
mkdir -p "$stage/third_party/xense-roboguard" "$stage/third_party/libpytianji/libpytianji/include"
git -C "$1" archive --output="$stage/filter.tar" c448b5780ac45fb6491005509de32ffee1d4f249 native/tianji_roboguard
tar xf "$stage/filter.tar" -C "$stage"
git -C "$2" archive --output="$stage/guard.tar" d7cf40042e47896c449a6ee3e6abb8b8605b466d
tar xf "$stage/guard.tar" -C "$stage/third_party/xense-roboguard"
git -C "$3" show 0be1568530c1162d878874848ddd98845f599533:libpytianji/include/command_filter.h > "$stage/third_party/libpytianji/libpytianji/include/command_filter.h"

# Give this rebuild its own version so pip cannot reuse the old static library.
sed -i 's/^version = "0.1.0"$/version = "0.1.0+rg0.2.0"/; s/"xense-roboguard==0.1.0"/"xense-roboguard==0.2.0", "libpytianji==0.1.4"/' "$stage/native/tianji_roboguard/pyproject.toml"
python -m pip wheel --no-deps "$stage/native/tianji_roboguard" -w "$XMV_WHEEL_DIR"
