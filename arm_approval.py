"""Compatibility import for the separately installed Jetson arm tools."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))
from charging_robot.arm import arm_approval as _implementation
if __name__ == "__main__":
    _implementation.main()
sys.modules[__name__] = _implementation
