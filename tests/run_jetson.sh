#!/usr/bin/env bash
# Source validation and synthetic tests. Does not start ROS or connect to devices.
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$PWD/src:$PWD:$PWD/tests:${PYTHONPATH:-}"
for suite in test_jetson_package.py test_panel_feedback.py test_december_vision.py; do
    /usr/bin/python3 "tests/$suite"
done
