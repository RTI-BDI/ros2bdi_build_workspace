#!/bin/bash
# run-headless: run a command on a virtual X display (Xvfb), i.e. without a physical screen.
#
#   run-headless <command> [args...]
#
# It is used to run Webots inside a docker container, e.g.:
#   WEBOTS_STREAM=1 run-headless ros2 launch webots_ros2_simulations blocks_world.launch.py
#
# Why not plain "xvfb-run": as the main process of a container, xvfb-run may hang forever
# waiting for Xvfb to signal that it is ready; moreover it always tries display :99 first, and
# display numbers collide between containers that share the host network namespace
# (X servers also listen on an abstract socket, which is per network namespace).
# Here Xvfb itself picks a free display number (-displayfd).
# The screen size can be changed with WEBOTS_XVFB_SCREEN (default 1280x720x24).
set -u

screen="${WEBOTS_XVFB_SCREEN:-1280x720x24}"
display_file="$(mktemp /tmp/run-headless.XXXXXX)"

Xvfb -displayfd 3 -screen 0 "$screen" -nolisten tcp 3>"$display_file" &
xvfb_pid=$!

cleanup() {
    kill "$xvfb_pid" 2>/dev/null
    wait "$xvfb_pid" 2>/dev/null
    rm -f "$display_file"
}
trap cleanup EXIT INT TERM

# wait (max 10s) until Xvfb has chosen a free display number and opened its socket
display_number=""
for _ in $(seq 1 100); do
    if [ -s "$display_file" ]; then
        display_number="$(tr -dc '0-9' < "$display_file")"
        if [ -n "$display_number" ] && [ -S "/tmp/.X11-unix/X$display_number" ]; then
            break
        fi
    fi
    if ! kill -0 "$xvfb_pid" 2>/dev/null; then
        break
    fi
    sleep 0.1
done

if [ -z "$display_number" ] || [ ! -S "/tmp/.X11-unix/X$display_number" ]; then
    echo "run-headless: could not start Xvfb (virtual display)" >&2
    exit 1
fi

export DISPLAY=":$display_number"
echo "run-headless: virtual display DISPLAY=$DISPLAY ($screen)"

"$@"
status=$?
exit $status
