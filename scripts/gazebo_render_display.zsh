#!/usr/bin/env zsh

# Gazebo Classic + OGRE can crash on the desktop GLX display on this machine.
# Use a nested X server for repeatable camera rendering during experiments.

airport_start_gazebo_render_display() {
  if [[ "${AIRPORT_USE_XEPHYR:-true}" != "true" ]]; then
    return 0
  fi

  if ! command -v Xephyr >/dev/null 2>&1; then
    echo "[WARN] Xephyr is not installed; using existing DISPLAY=${DISPLAY:-}"
    return 0
  fi

  local display="${AIRPORT_XEPHYR_DISPLAY:-:99}"
  local screen="${AIRPORT_XEPHYR_SCREEN:-1280x720x24}"
  local display_num="${display#:}"
  local log_path="${AIRPORT_XEPHYR_LOG:-/tmp/airport_inspection_xephyr_${display_num}.log}"

  if ! xdpyinfo -display "${display}" >/dev/null 2>&1; then
    echo "[INFO] Starting Xephyr ${display} for Gazebo rendering"
    Xephyr "${display}" -screen "${screen}" -ac -nolisten tcp >"${log_path}" 2>&1 &
    AIRPORT_XEPHYR_PID=$!
    sleep 1

    if ! xdpyinfo -display "${display}" >/dev/null 2>&1; then
      echo "[ERROR] Xephyr ${display} did not become ready. See ${log_path}"
      return 1
    fi
  fi

  export DISPLAY="${display}"
  export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
  export MESA_LOADER_DRIVER_OVERRIDE="${MESA_LOADER_DRIVER_OVERRIDE:-llvmpipe}"
  echo "[INFO] Gazebo render display: DISPLAY=${DISPLAY}, renderer=llvmpipe/Xephyr"
}

airport_stop_gazebo_render_display() {
  if [[ -n "${AIRPORT_XEPHYR_PID:-}" ]]; then
    kill "${AIRPORT_XEPHYR_PID}" >/dev/null 2>&1 || true
    wait "${AIRPORT_XEPHYR_PID}" >/dev/null 2>&1 || true
  fi
}
