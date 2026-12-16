#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
set -u
repo=$(cd "$(dirname "$0")"/.. && pwd)
export OAFD_WS=${OAFD_WS:-$HOME/oafd_ws}
export TORCH_BUILD=${TORCH_BUILD:-cpu}
mkdir -p "$OAFD_WS/src"
OAFD_WS=$(cd "$OAFD_WS" && pwd)
if [[ ! -e "$OAFD_WS/src/oafd" ]]; then ln -s "$repo" "$OAFD_WS/src/oafd"; fi
[[ "$OAFD_WS/src/oafd" -ef "$repo" ]] || { echo 'OAFD_WS already contains a different oafd checkout' >&2; exit 1; }
"$repo/tools/vendor.sh"
cd "$OAFD_WS"
catkin_make -DCMAKE_BUILD_TYPE=Release -DOAFD_VENDOR="$OAFD_WS/vendor" \
    -DOAFD_TORCH="$OAFD_WS/vendor/$TORCH_BUILD/libtorch" -j"${JOBS:-2}"
echo "Run: source $OAFD_WS/devel/setup.bash"
