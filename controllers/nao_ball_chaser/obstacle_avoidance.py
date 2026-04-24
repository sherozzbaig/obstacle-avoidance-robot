"""
obstacle_avoidance.py
---------------------
Reactive obstacle avoidance using NAO's two chest sonars.

The abstraction here is deliberately thin: we expose `read()` for raw
distances, `obstacle_detected()` for a boolean with hysteresis support,
and `suggest_turn()` to tell the FSM which way to steer away.

Swap in more DistanceSensor devices (e.g. leg infrared rangefinders on
some NAO PROTOs) by extending the `sensor_names` list — the rest of the
code paths (`.min`, `.suggest_turn`) will keep working.
"""

from __future__ import annotations

import math
from typing import Dict, List, Tuple

import config


class ObstacleAvoider:
    """Abstraction over any number of NAO DistanceSensors."""

    def __init__(self, robot, timestep: int, sensor_names: List[str] = None):
        if sensor_names is None:
            sensor_names = [config.SONAR_LEFT_NAME, config.SONAR_RIGHT_NAME]

        self._left_name = config.SONAR_LEFT_NAME
        self._right_name = config.SONAR_RIGHT_NAME
        self._sensors: List[Tuple[str, object]] = []

        for name in sensor_names:
            dev = robot.getDevice(name)
            if dev is None:
                print(f"[obstacle] WARNING: sensor '{name}' not found; skipping.")
                continue
            dev.enable(timestep)
            self._sensors.append((name, dev))

        if not self._sensors:
            print("[obstacle] WARNING: no distance sensors were found. "
                  "AVOID state will never trigger.")

    # ---- raw reads -------------------------------------------------------

    def read(self) -> Dict[str, float]:
        """Return a dict of sensor_name -> distance (metres)."""
        out: Dict[str, float] = {}
        for name, dev in self._sensors:
            out[name] = dev.getValue()
        if not out:
            return {"left": math.inf, "right": math.inf, "min": math.inf}

        left = out.get(self._left_name, math.inf)
        right = out.get(self._right_name, math.inf)
        out["left"] = left
        out["right"] = right
        out["min"] = min(out.values())
        return out

    # ---- detection -------------------------------------------------------

    def obstacle_detected(self, threshold: float = None) -> bool:
        """True if anything is closer than `threshold` (metres)."""
        if threshold is None:
            threshold = config.OBSTACLE_THRESHOLD_M
        return self.read()["min"] < threshold

    def path_clear(self, threshold: float = None) -> bool:
        """Hysteresis counterpart. Uses the (larger) clear threshold."""
        if threshold is None:
            threshold = config.OBSTACLE_CLEAR_THRESHOLD_M
        return self.read()["min"] > threshold

    # ---- avoidance policy ------------------------------------------------

    def suggest_turn(self) -> str:
        """
        Decide which way to turn while in AVOID.
        Returns one of: 'left', 'right', 'backward'.

        Logic: turn toward the side that has MORE space.  If both sides are
        close (obstacle dead ahead against a wall), step backward instead.
        """
        r = self.read()
        left = r["left"]
        right = r["right"]

        # Both sides blocked → back up.
        if (left < config.OBSTACLE_THRESHOLD_M
                and right < config.OBSTACLE_THRESHOLD_M
                and abs(left - right) < 0.05):
            return "backward"

        return "left" if left > right else "right"
