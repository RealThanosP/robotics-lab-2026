#!/usr/bin/env bash
# Quick script to run ROS 2 Foxy with current folder mounted and GUI forwarded (Hyprland / Xwayland)

WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

docker run -it --rm \
  --net=host \
  --ipc=host \
  -e DISPLAY="${DISPLAY}" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "${WORKSPACE_DIR}:/workspaces/ecedk703-2026" \
  -w /workspaces/ecedk703-2026 \
  -u "$(id -u):$(id -g)" \
  -e HOME=/tmp \
  osrf/ros:foxy-desktop \
  bash -c "source /opt/ros/foxy/setup.bash && exec bash"
