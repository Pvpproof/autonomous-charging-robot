"""Compatibility import for the separately installed Jetson arm tools."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))
from charging_robot.shared import json_file as _implementation
sys.modules[__name__] = _implementation
