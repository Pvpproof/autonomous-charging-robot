#!/usr/bin/env bash
# Source validation and synthetic tests. Does not start ROS or connect to devices.
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$PWD/src:$PWD:$PWD/tests:$PWD/patches/jetson/nova2_tools:$PWD/patches/jetson/charging_socket_vision:${PYTHONPATH:-}"
for suite in test_jetson_package.py test_panel_feedback.py test_parking_witness.py test_december_vision.py \
             test_observation_hint.py test_camera_handoff.py test_home_recheck.py test_preflight_feedback.py \
             test_fresh_recovery.py test_fresh_handoff.py test_home_refresh.py test_home_depth_gap.py test_recapture.py \
             test_rim_consensus.py test_v3_marker.py test_v3_stream_start.py test_feedback_deadline.py; do
    /usr/bin/python3 -m unittest -v "${suite%.py}"
done
