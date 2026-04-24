"""
fsm.py
------
Finite State Machine for the NAO ball-chaser.

States:
    SEARCH    — rotate in place scanning for the ball.
    APPROACH  — walk toward the ball with proportional (discrete) steering.
    AVOID     — reactive sidestep / turn away from a sonar-detected obstacle.
    ARRIVED   — terminal state; stop and (optionally) face the ball.
"""

from __future__ import annotations

from enum import Enum

import config
from perception import BallDetection, Perception
from obstacle_avoidance import ObstacleAvoider
from nao_motion import NaoMotion


class State(Enum):
    SEARCH   = "SEARCH"
    APPROACH = "APPROACH"
    AVOID    = "AVOID"
    ARRIVED  = "ARRIVED"


class FSM:
    def __init__(self,
                 perception: Perception,
                 avoidance: ObstacleAvoider,
                 motion: NaoMotion,
                 ball_node=None,
                 self_node=None):
        self.perception = perception
        self.avoidance = avoidance
        self.motion = motion
        self.ball_node = ball_node
        self.self_node = self_node

        self.state: State = State.SEARCH
        self._state_entry_time: float = 0.0

        # Debounce counters
        self._detect_counter = 0
        self._lost_counter = 0
        self._obstacle_counter = 0
        self._clear_counter = 0

        # Most recent sensor snapshot, useful for logging.
        self.last_detection: BallDetection = None
        self.last_sonar: dict = None

    def update(self, t: float) -> None:
        """Sense, decide, act."""
        det = self.perception.detect()
        sonar = self.avoidance.read()
        self.last_detection = det
        self.last_sonar = sonar

        self._update_counters(det, sonar)

        new_state = self._decide(t, det, sonar)
        if new_state is not self.state:
            self._transition(new_state, t)

        # Always re-assert the correct action for the current state.
        self._act(det)


    def _update_counters(self, det: BallDetection, sonar: dict) -> None:
        # Ball counters
        if det.found and det.confidence >= config.BALL_CONFIDENCE_THRESHOLD:
            self._detect_counter += 1
            self._lost_counter = 0
        else:
            self._lost_counter += 1
            self._detect_counter = 0

        # Obstacle counters
        if sonar["min"] < config.OBSTACLE_THRESHOLD_M:
            self._obstacle_counter += 1
            self._clear_counter = 0
        elif sonar["min"] > config.OBSTACLE_CLEAR_THRESHOLD_M:
            self._clear_counter += 1
            self._obstacle_counter = 0

    def _decide(self, t: float, det: BallDetection, sonar: dict) -> State:
        # Enforce minimum dwell time in every state.
        if (t - self._state_entry_time) < config.MIN_DWELL_TIME_S:
            return self.state

        if self.state is State.SEARCH:
            if self._detect_counter >= config.MIN_DETECT_FRAMES:
                return State.APPROACH

        elif self.state is State.APPROACH:
            # Ground-truth distance check via supervisor node positions.
            # This is the most reliable arrival signal because it doesn't
            # depend on the ball being in camera view or sonar cone.
            if self.ball_node is not None and self.self_node is not None:
                bt = self.ball_node.getField("translation").getSFVec3f()
                st = self.self_node.getField("translation").getSFVec3f()
                dx = bt[0] - st[0]
                dy = bt[1] - st[1]
                distance = (dx*dx + dy*dy) ** 0.5
                if distance < 0.4:
                    return State.ARRIVED

            # Arrival: only trigger when the ball is clearly in front and close.
            # Both conditions must hold to avoid false-triggering on goals/walls.
            sonar_close = sonar["min"] < config.ARRIVAL_DISTANCE_M
            ball_big    = det.found and det.area_px >= config.ARRIVAL_MIN_AREA_PX
            ball_low    = det.found and det.cy > (self.perception.height * 0.85)

            # Must see the ball AND sonar must confirm something close.
            # The ball_just_lost fallback is removed because it false-triggers
            # when NAO overshoots and walks into a goal or wall.
            if (sonar_close and ball_big) or (ball_low and sonar_close):
                return State.ARRIVED
            if self._obstacle_counter >= config.MIN_OBSTACLE_FRAMES:
                return State.AVOID
            if self._lost_counter >= config.LOST_FRAMES:
                return State.SEARCH

        elif self.state is State.AVOID:
            if self._clear_counter >= config.MIN_CLEAR_FRAMES:
                if det.found:
                    return State.APPROACH
                if self._lost_counter >= config.LOST_FRAMES:
                    return State.SEARCH
                # Else stay in AVOID until we see the ball or fully time out.

        elif self.state is State.ARRIVED:
            # Sticky terminal state by design.
            pass

        return self.state

    def _transition(self, new_state: State, t: float) -> None:
        print(f"[fsm] {self.state.value} -> {new_state.value}  (t={t:.2f}s)")
        # Reset all debounce counters on any transition — we want the new
        # state to be evaluated fresh against fresh data.
        self._detect_counter = 0
        self._lost_counter = 0
        self._obstacle_counter = 0
        self._clear_counter = 0
        self.motion.stop()
        self.state = new_state
        self._state_entry_time = t

    # State actions

    def _act(self, det: BallDetection) -> None:
        if self.state is State.SEARCH:
            self._act_search()
        elif self.state is State.APPROACH:
            self._act_approach(det)
        elif self.state is State.AVOID:
            self._act_avoid()
        elif self.state is State.ARRIVED:
            self._act_arrived()

    def _act_search(self) -> None:
        # Rotate slowly in place. Pick a single direction so the scan
        # sweep is predictable (easier to debug than alternating).
        self.motion.command("turn_left_small", loop=True)

    def _act_approach(self, det: BallDetection) -> None:
        # Discrete proportional steering: if the ball is far off-centre,
        # turn toward it; otherwise walk forward.
        if not det.found:
            # Ball flickered out for a tick — keep walking forward; if it
            # stays gone, the lost_counter will flip us to SEARCH.
            self.motion.command("forward", loop=True)
            return

        err = self.perception.heading_error(det)
        abs_err = abs(err)

        if abs_err < config.HEADING_DEADBAND:
            self.motion.command("forward", loop=True)
        else:
            big = abs_err > config.BIG_TURN_ERROR
            if err < 0:          # ball is to the left of image centre
                self.motion.command(
                    "turn_left_big" if big else "turn_left_small",
                    loop=False)
            else:                # ball is to the right
                self.motion.command(
                    "turn_right_big" if big else "turn_right_small",
                    loop=False)

    def _act_avoid(self) -> None:
        """Steer AWAY from the obstacle detected by sonar.

        Policy: turn toward whichever side has more clearance. If the
        left sonar reads farther away, turn left (obstacle is on the
        right, so left is safer). Vice versa for right. If both sonars
        read close, back up.
        """
        sonar = self.last_sonar
        if sonar is None:
            self.motion.command("backward", loop=False)
            return

        # Turn toward the side with MORE clearance (opposite side from
        # the obstacle).
        if sonar["left"] > sonar["right"]:
            # Obstacle on the right -> turn left to go around it
            self.motion.command("turn_left_big", loop=False)
        elif sonar["right"] > sonar["left"]:
            # Obstacle on the left -> turn right to go around it
            self.motion.command("turn_right_big", loop=False)
        else:
            # Both sides equally blocked — back up
            self.motion.command("backward", loop=False)

    def _act_arrived(self) -> None:
        # Stop and wave once to signal we got there. The wave clip is
        # non-looping; after it ends NaoMotion.is_done() becomes True and
        # the robot stands still.
        if self.motion.current() != "wave":
            self.motion.command("wave", loop=False)
