#!/usr/bin/env bash
# Run a command (or a shell) in the build/eval container.
#
#   docker/run.sh                 # interactive shell
#   docker/run.sh <cmd...>        # run a command in a fresh container
#
# Image: vio-ros2:humble (built from vio_test/docker/ros2: Ubuntu 22.04, OpenCV 4.5, Eigen 3.4,
# Ceres 2.2, evo, numpy/scipy). Override with LS_IMAGE.
#
# Mounts:
#   this repo   -> /light_slam
#   $LS_DATA    -> /data       (datasets; default ~/Workspace/vio_data, read-only)
#   $VIO_TEST   -> /vio_test   (predecessor repo, read-only; baselines are imported from it)
set -euo pipefail

REPO="$(cd "$(dirname "$0")/.." && pwd)"
LS_DATA="${LS_DATA:-$HOME/Workspace/vio_data}"
VIO_TEST="${VIO_TEST:-$HOME/Workspace/vio_test}"
IMAGE="${LS_IMAGE:-vio-ros2:humble}"

TTY_ARGS=(-i)
[ -t 0 ] && TTY_ARGS=(-it)
CMD=(bash)
[ $# -gt 0 ] && CMD=(bash -c "$*")

exec docker run --rm "${TTY_ARGS[@]}" \
    --name "light-slam-$$-$RANDOM" \
    -v "$REPO":/light_slam \
    -v "$LS_DATA":/data:ro \
    -v "$VIO_TEST":/vio_test:ro \
    -v light-slam-ccache:/home/dev/.ccache \
    -e CCACHE_DIR=/home/dev/.ccache \
    -e LS_DATA=/data \
    -w /light_slam \
    "$IMAGE" "${CMD[@]}"
