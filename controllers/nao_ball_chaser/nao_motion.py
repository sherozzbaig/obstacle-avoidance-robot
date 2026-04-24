"""
nao_motion.py
-------------
Supervisor-based locomotion for NAO.

Rationale:
    NAO's Webots .motion files (Forwards, TurnLeft40, etc.) are keyframe
    animations recorded without active balance feedback. Played back in
    simulation they are prone to toppling, especially on an uneven field
    or after physics settling.  For a reliable FSM demo we side-step the
    walk entirely and move the robot directly through the Supervisor API.

    This looks less "natural" (NAO glides with limb animation playing
    on top) but every state transition happens reliably and visibly.

API matches the original motion-file version so fsm.py is untouched:
    command(key, loop)  - issue a high-level motion command
    stop()              - halt all motion
    is_done()           - whether the current non-looping action is over
"""

from __future__ import annotations

import math
import os
from typing import Dict, Optional

from controller import Motion, Supervisor

import config


# Pre-recorded .motion clips still used for arm animation (looks nice
# visually) and for the final wave on ARRIVED. Locomotion itself is
# supervisor-driven.
_MOTION_FILES = {
    "wave":              "HandWave.motion",
}


# Translation/rotation rates — tuned to look like a brisk walk.
FORWARD_SPEED_M_S   = 0.8    # metres per second while "walking"
BACKWARD_SPEED_M_S  = 0.4
TURN_SPEED_RAD_S    = 1.5    # radians per second while "turning"


class NaoMotion:
    """Supervisor-based locomotion. Same interface as the old class."""

    def __init__(self, robot: Supervisor, motions_dir: str = None):
        # The caller passes a Robot(); we need it to be a Supervisor to
        # use getSelf() for position control.  In the .wbt, the chaser
        # must have `supervisor TRUE`.
        self.robot = robot
        motions_dir = motions_dir or config.MOTIONS_DIR

        # Grab our own body node so we can translate/rotate it.
        self._self_node = robot.getSelf()
        if self._self_node is None:
            print("[motion] WARNING: getSelf() returned None. "
                  "Check that the robot has `supervisor TRUE` in the .wbt.")
        self._translation_field = (
            self._self_node.getField("translation") if self._self_node else None)
        self._rotation_field = (
            self._self_node.getField("rotation") if self._self_node else None)

        # Load any .motion clips we still want (wave, etc.).
        self._motions: Dict[str, Motion] = {}
        for key, filename in _MOTION_FILES.items():
            path = os.path.join(motions_dir, filename)
            m = Motion(path)
            if m.isValid():
                self._motions[key] = m
            else:
                print(f"[motion] WARNING: could not load {path}")

        self._current_key: Optional[str] = None
        self._timestep_s = robot.getBasicTimeStep() / 1000.0

    # ------------------------------------------------------------------
    # Internal: read/write pose through the Supervisor fields
    # ------------------------------------------------------------------
    def _get_pose(self):
        if self._translation_field is None:
            return None, None
        t = self._translation_field.getSFVec3f()        # [x, y, z]
        r = self._rotation_field.getSFRotation()        # [ax, ay, az, angle]
        return t, r

    def _set_pose(self, t, r):
        if self._translation_field is None:
            return
        self._translation_field.setSFVec3f(t)
        self._rotation_field.setSFRotation(r)

    def _yaw(self, r):
        """Extract yaw (rotation around world Z) from an axis-angle rotation."""
        ax, ay, az, angle = r
        # For a rotation purely around +Z, yaw == angle * sign(az).
        return angle * (1.0 if az >= 0 else -1.0)

    def _advance(self, forward_m: float, turn_rad: float) -> None:
        """Integrate one step of motion into the pose fields.

        Calls resetPhysics BEFORE and AFTER the pose write so that
        Webots' physics engine cannot drag NAO back to its previous
        position between ticks. Without the post-write reset, foot
        friction cancels the supervisor translation and NAO appears
        pinned in place.
        """
        t, r = self._get_pose()
        if t is None:
            return

        # Kill accumulated momentum/contact forces before moving.
        if self._self_node is not None:
            self._self_node.resetPhysics()

        yaw = self._yaw(r)
        yaw_new = yaw + turn_rad

        t[0] += forward_m * math.cos(yaw_new)
        t[1] += forward_m * math.sin(yaw_new)
        # Clamp Z to spawn height so physics can't make NAO sink or tip.
        t[2] = 0.34

        r_new = [0.0, 0.0, 1.0, yaw_new]
        self._translation_field.setSFVec3f(t)
        self._rotation_field.setSFRotation(r_new)

        # Zero physics AGAIN so the engine doesn't spring NAO back on
        # the next simulation step.
        if self._self_node is not None:
            self._self_node.resetPhysics()

    # ------------------------------------------------------------------
    # Public API — identical to the old motion-file version
    # ------------------------------------------------------------------
    def command(self, key: str, loop: bool = True) -> None:
        """
        Issue a high-level motion command.
        This is called from fsm.py every tick.  We translate the symbolic
        command into a per-tick displacement and rotation.
        """
        self._current_key = key

        dt = self._timestep_s

        if key == "forward":
            self._advance(FORWARD_SPEED_M_S * dt, 0.0)
        elif key == "backward":
            self._advance(-BACKWARD_SPEED_M_S * dt, 0.0)
        elif key in ("turn_left_small", "turn_left_big"):
            self._advance(0.0, +TURN_SPEED_RAD_S * dt)
        elif key in ("turn_right_small", "turn_right_big"):
            self._advance(0.0, -TURN_SPEED_RAD_S * dt)
        elif key == "side_left":
            # Sidestep = translate perpendicular to current heading.
            t, r = self._get_pose()
            if t:
                yaw = self._yaw(r) + math.pi / 2
                t[0] += FORWARD_SPEED_M_S * dt * math.cos(yaw)
                t[1] += FORWARD_SPEED_M_S * dt * math.sin(yaw)
                self._set_pose(t, r)
        elif key == "side_right":
            t, r = self._get_pose()
            if t:
                yaw = self._yaw(r) - math.pi / 2
                t[0] += FORWARD_SPEED_M_S * dt * math.cos(yaw)
                t[1] += FORWARD_SPEED_M_S * dt * math.sin(yaw)
                self._set_pose(t, r)
        elif key == "wave":
            m = self._motions.get("wave")
            if m is not None and (m.isOver() or not loop):
                m.play()
        # Unknown keys (e.g. "stand_up_front") become no-ops.

    def stop(self) -> None:
        """No-op: supervisor-driven motion stops automatically when no
        command is issued.  We keep this method for API compatibility."""
        self._current_key = None

    def current(self) -> Optional[str]:
        return self._current_key

    def is_done(self) -> bool:
        # For supervisor-driven motion, every tick's command finishes
        # within that tick.
        if self._current_key == "wave":
            m = self._motions.get("wave")
            return m is None or m.isOver()
        return True
