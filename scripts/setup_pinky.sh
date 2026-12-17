#!/usr/bin/env bash
# One-time Pinky setup (and rebuild after updates). Not needed per match.
#   cd ~/NILARM && ./scripts/setup_pinky.sh [--no-command]
# Builds only the robot packages into .pinky_ws/ and links `nilarm` and
# `nilarm-start` into ~/.local/bin. No sudo, no ~/.bashrc edits.
set -eo pipefail

PACKAGES=(interfaces_pkg pinky_camera_drive pinky_media nilarm_bringup)
repo="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
scripts="${repo}/src/nilarm_bringup/scripts"

source "${scripts}/nilarm_env.sh" || exit 1
echo "NILARM repo: ${NILARM_REPO}  ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"

missing=0
for pkg in pinky_bringup camera_pkg rosidl_default_generators std_srvs nav_msgs; do
    if ! ros2 pkg prefix "${pkg}" >/dev/null 2>&1; then
        echo "MISSING ROS package: ${pkg}" >&2
        missing=1
    fi
done
for mod in cv2 numpy pinkylib pinky_lcd PIL; do
    if ! python3 -c "import ${mod}" 2>/dev/null; then
        echo "MISSING Python module: ${mod}" >&2
        missing=1
    fi
done
(( missing == 0 )) || { echo "Fix the missing dependencies above first." >&2; exit 1; }

if grep -qs 'LIBCAMERA_IPA_MODULE_PATH' "$HOME/.bashrc"; then
    echo "NOTE: ~/.bashrc exports custom libcamera paths globally. nilarm ignores"
    echo "      them (camera node gets them from the launch); removing them is optional."
fi

cd "${NILARM_REPO}"
colcon --log-base "${NILARM_WS}/log" build --symlink-install \
    --base-paths src \
    --build-base "${NILARM_WS}/build" --install-base "${NILARM_WS}/install" \
    --packages-select "${PACKAGES[@]}" \
    --allow-overriding pinky_camera_drive pinky_media

if [[ "$1" != "--no-command" ]]; then
    mkdir -p "$HOME/.local/bin"
    ln -sfn "${scripts}/nilarm" "$HOME/.local/bin/nilarm"
    ln -sfn "${scripts}/nilarm-start" "$HOME/.local/bin/nilarm-start"
    # Opens the HSV calibrator on the laptop screen (calibrator runs there).
    ln -sfn "${repo}/scripts/start_remote_hsv_calibrate.sh" "$HOME/.local/bin/ksam_hsv_calibrate"
    # 7th KSAM match: laptop arm build + /harvest restart, then nilarm.
    ln -sfn "${repo}/scripts/ksam_nilarm_7th" "$HOME/.local/bin/ksam_nilarm_7th"
    # 8th KSAM match: same flow, laptop arm also loads green -> defect bin.
    ln -sfn "${repo}/scripts/ksam_nilarm_8th" "$HOME/.local/bin/ksam_nilarm_8th"
    # Before the match: laptop /harvest server only (arm stays still).
    ln -sfn "${repo}/scripts/ksam_nilarm_ready" "$HOME/.local/bin/ksam_nilarm_ready"
    # Pre-match check (read-only): Pinky + laptop arm + link, then a verdict.
    ln -sfn "${repo}/scripts/ksam_check" "$HOME/.local/bin/ksam_check"
    # Drive-only test: no laptop/arm, ENTER departs STATION.
    ln -sfn "${repo}/scripts/pinky_drive_test" "$HOME/.local/bin/pinky_drive_test"
    echo "Installed: ~/.local/bin/nilarm, ~/.local/bin/nilarm-start, ~/.local/bin/ksam_hsv_calibrate, ~/.local/bin/ksam_nilarm_7th, ~/.local/bin/ksam_nilarm_8th, ~/.local/bin/ksam_nilarm_ready, ~/.local/bin/ksam_check, ~/.local/bin/pinky_drive_test"
    case ":$PATH:" in
        *":$HOME/.local/bin:"*) ;;
        *) echo "~/.local/bin is not on PATH in this shell; open a new login shell (ssh again)." ;;
    esac
fi

cat <<'USAGE'

Ready. One time for the laptop link: ./scripts/setup_remote_harvest.sh <user>@<laptop_ip>
Every match:
  nilarm          # starts Pinky + laptop /harvest server, checks everything, then STARTs
  ksam_nilarm_ready # before the match (8th): laptop /harvest server only (arm stays still)
  ksam_nilarm_7th # 7th KSAM: rebuild + restart laptop /harvest first, then nilarm
  ksam_nilarm_8th # 8th KSAM: same, the arm also loads green pumpkins into the defect bin
  pinky_drive_test # drive only (no laptop/arm); press ENTER at STATION to depart
If a check fails the robot stays stopped; fix it and run `nilarm-start`.
Do not run the laptop camera_straight_drive (exactly one drive node allowed).
USAGE
