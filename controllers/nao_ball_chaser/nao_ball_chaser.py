"""
nao_ball_chaser.py
------------------
Main Webots controller entry point.

This version uses a Supervisor handle instead of a Robot handle so that
the locomotion module can drive the chaser's position directly, bypassing
the unreliable .motion-file walk cycle.  The .wbt must have
`supervisor TRUE` on the CHASER Nao node.
"""

from __future__ import annotations

import sys
import traceback

from controller import Supervisor

import config
from perception import Perception
from obstacle_avoidance import ObstacleAvoider
from nao_motion import NaoMotion
from fsm import FSM


STARTUP_SETTLE_DURATION_S = 1.0


def _setup_devices(robot: Supervisor, timestep: int):
    camera = robot.getDevice(config.CAMERA_NAME)
    if camera is None:
        raise RuntimeError(f"Camera '{config.CAMERA_NAME}' not found.")
    camera.enable(timestep)
    return camera


def list_devices(robot: Supervisor) -> None:
    print("------ NAO devices ------")
    n = robot.getNumberOfDevices()
    for i in range(n):
        d = robot.getDeviceByIndex(i)
        print(f"  [{i:02d}] {d.getName():<30s}  type={type(d).__name__}")
    print("-------------------------")


def main() -> int:
    robot = Supervisor()
    timestep = int(robot.getBasicTimeStep())

    list_devices(robot)
    camera = _setup_devices(robot, timestep)

    perception = Perception(camera, config.BALL_COLOR)
    avoidance  = ObstacleAvoider(robot, timestep)
    motion     = NaoMotion(robot, config.MOTIONS_DIR)
    ball_node = robot.getFromDef("TARGET_BALL")
    if ball_node is None:
        print("[main] WARNING: TARGET_BALL node not found in world")
    fsm        = FSM(perception, avoidance, motion, ball_node=ball_node, self_node=robot.getSelf())

    print(f"[main] Controller ready (Supervisor mode). timestep={timestep} ms, "
          f"camera={camera.getWidth()}x{camera.getHeight()}, "
          f"ball_color={config.BALL_COLOR}")

    print(f"[main] Settle phase: waiting {STARTUP_SETTLE_DURATION_S:.1f}s")
    settle_ticks = int(STARTUP_SETTLE_DURATION_S * 1000 / timestep)
    for _ in range(settle_ticks):
        if robot.step(timestep) == -1:
            return 0
    print("[main] FSM is now in control.")

    tick = 0
    while robot.step(timestep) != -1:
        t = robot.getTime()
        try:
            fsm.update(t)
        except Exception:
            traceback.print_exc()

        if tick % config.DEBUG_LOG_EVERY_N_TICKS == 0:
            det = fsm.last_detection
            son = fsm.last_sonar
            det_str = (f"ball=FOUND cx={det.cx:.0f} area={det.area_px} "
                       f"conf={det.confidence:.4f}") if (det and det.found) \
                      else "ball=---"
            son_str = (f"sonar L={son['left']:.2f} R={son['right']:.2f}"
                       if son else "sonar=---")
            print(f"[t={t:6.2f}s] state={fsm.state.value:<8s} {det_str}  {son_str}")
        tick += 1

    return 0


if __name__ == "__main__":
    sys.exit(main())
