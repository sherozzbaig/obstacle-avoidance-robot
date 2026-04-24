# NAO Ball-Chaser

Autonomous NAO controller for Webots (R2023b / R2025a). Finds a colored
ball with RGB segmentation, walks to it with a proportional-steering FSM,
and avoids obstacles reactively via NAO's sonars. No ML.

See [`ARCHITECTURE.md`](ARCHITECTURE.md) for the full design doc.

## Quick start

1. Drop the contents into your Webots project root:
   ```
   my_projectNAO/
   ├── worlds/nao_ball_chaser.wbt                    # from this bundle
   ├── motions/                                       # already in your project
   └── controllers/nao_ball_chaser/*.py               # from this bundle
   ```
2. Make sure `numpy` is available to Webots' Python. In a terminal:
   ```
   pip install numpy
   ```
   (or add to the Python interpreter that Webots is configured to use).
3. Open `worlds/nao_ball_chaser.wbt` in Webots. If the
   `RobotstadiumSoccerField` PROTO name does not resolve in your Webots
   version, either:
   - use the fallback green `Plane` that's already in the .wbt, or
   - find the correct PROTO name via `Add Node → PROTO nodes` and update
     the `EXTERNPROTO` line.
4. Press ▶ in Webots. Watch the console for the
   `------ NAO devices ------` dump and the throttled state log.

## If it doesn't work on the first try

The single most common issue is a device-name mismatch. The controller
prints every device on the robot during startup — if your Webots version
names the cameras or sonars differently, just update the constants at
the top of `controllers/nao_ball_chaser/config.py`:

```python
CAMERA_NAME      = "CameraTop"
SONAR_LEFT_NAME  = "Sonar/Left"
SONAR_RIGHT_NAME = "Sonar/Right"
```

Second most common: no ball detection. See `ARCHITECTURE.md §7.1 step 2`
for the threshold tuning recipe.

## File layout

```
controllers/nao_ball_chaser/
├── nao_ball_chaser.py        # entry point (must match folder name)
├── config.py                 # all tunables
├── fsm.py                    # FSM: SEARCH / APPROACH / AVOID / ARRIVED
├── perception.py             # RGB segmentation → BallDetection
├── obstacle_avoidance.py     # sonar abstraction
└── nao_motion.py             # wraps .motion file playback
```
