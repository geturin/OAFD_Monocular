#!/usr/bin/env bash
set -eo pipefail
source /ws/devel/setup.bash
if [[ -z ${DISPLAY:-} && $1 == roslaunch ]]; then
    export DISPLAY=:99
    Xvfb "$DISPLAY" -screen 0 1280x720x24 -nolisten tcp &
fi
exec "$@"
