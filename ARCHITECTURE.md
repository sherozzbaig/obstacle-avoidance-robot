# NAO Ball-Chaser — Architecture

Python-based autonomous NAO controller for Webots **R2023b / R2025a**.
RGB ball detection, FSM (`SEARCH → APPROACH → AVOID → ARRIVED`), sonar
obstacle avoidance, no ML.

---

## 1. Overview

The controller is organised as four co-operating modules — **Perception**
(camera RGB segmentation → ball centroid & area), **ObstacleAvoidance**
(NAO sonars → near-field distance + suggested evasion side), **NaoMotion**
(abstraction over NAO's pre-recorded `.motion` clips, since Webots NAO
has no native walk API), and **FSM** (deterministic state machine that
turns sensor readings into motion commands). A single `main` controller
wires them together and runs the standard `robot.step(timestep)` loop.

---
## 2. World Setup Plan

Target Webots **R2023b** or **R2025a**. Both ship the NAO PROTO and
standard objects; the soccer-field PROTO naming has shifted between
versions, so confirm by typing `Robotstadium` into Webots'
`Add Node → PROTO nodes` search.

**PROTOs to use**

| Purpose | Webots PROTO | Fallback |
|---|---|---|
| Soccer field | `RobotstadiumSoccerField` (classic) | `Floor` + green `PBRAppearance`  |
| Goals | `RobotstadiumGoal` | `SoccerGoal`, or two `Box` primitives |
| Robot | `Nao` (Softbank NAO) | — |
| Ball | Plain `Solid { geometry Sphere }` with a bright `PBRAppearance` baseColor | — |

## 3. Architecture & Module Breakdown

### 3.1 Folder layout

```
my_projectNAO/
├── worlds/
│   └── nao_ball_chaser.wbt
├── motions/                       # standard NAO motion clips (already present)
│   ├── Forwards50.motion
│   ├── Backwards.motion
│   ├── TurnLeft40.motion
│   ├── TurnRight40.motion
│   ├── TurnLeft60.motion
│   ├── TurnRight60.motion
│   ├── SideStepLeft.motion
│   ├── SideStepRight.motion
│   └── HandWave.motion
├── protos/
│   └── Nao.proto                  # only if you need a customised NAO
└── controllers/
    └── nao_ball_chaser/           # folder name == controller name
        ├── nao_ball_chaser.py     # entry point (same name as folder!)
        ├── config.py              # ALL tunables
        ├── fsm.py                 # states + transitions
        ├── perception.py          # RGB segmentation
        ├── obstacle_avoidance.py  # sonar abstraction
        └── nao_motion.py          # wraps .motion file playback
```