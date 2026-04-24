"""
config.py
---------
All tunable parameters for the NAO ball-chaser controller.

Keep every "magic number" here so that tuning is a matter of editing one
file, not hunting through the codebase. Group constants by the module
that uses them.

Tested against Webots R2023b and R2025a with the standard NAO PROTO.
"""

# ---------------------------------------------------------------------------
# Device names  (edit these if you renamed devices in your .wbt)
# ---------------------------------------------------------------------------
# NAO exposes two cameras in Webots. CameraTop has a wider view of the field.
CAMERA_NAME      = "CameraTop"         # alt: "CameraBottom"
# NAO has two ultrasonic DistanceSensor nodes on the chest.
SONAR_LEFT_NAME  = "Sonar/Left"
SONAR_RIGHT_NAME = "Sonar/Right"

# Path (relative to the controller file) to the project-wide motions folder.
# The standard NAO Webots project ships .motion files there.
MOTIONS_DIR = "../../motions"

# ---------------------------------------------------------------------------
# Perception — RGB ball segmentation
# ---------------------------------------------------------------------------
# Target ball color. "yellow" is the most robust against the green field.
BALL_COLOR = "yellow"    # one of: "yellow", "red", "orange"

# Inclusive RGB thresholds per supported color. Webots returns BGRA images;
# perception.py handles the channel ordering. Tune these with the debug
# overlay enabled if your lighting differs from the defaults.
COLOR_THRESHOLDS = {
    "yellow": {"min": (120, 120,   0), "max": (255, 255, 140)},
    "red":    {"min": (150,   0,   0), "max": (255,  80,  80)},
    "orange": {"min": (180,  80,   0), "max": (255, 160,  60)},
}

# Minimum pixel count before we consider the mask to be "a ball".
# Below this we treat the detection as noise (e.g. yellow goal paint).
MIN_BALL_PIXELS = 40

# Confidence threshold (fraction of frame) to count as a solid detection.
BALL_CONFIDENCE_THRESHOLD = 0.0015   # ~0.15% of the image

# ---------------------------------------------------------------------------
# FSM — detection/loss counters (in controller ticks, not seconds)
# ---------------------------------------------------------------------------
# Must see the ball for this many consecutive frames before SEARCH -> APPROACH.
MIN_DETECT_FRAMES = 3

# Must lose the ball for this many consecutive frames before APPROACH -> SEARCH.
LOST_FRAMES = 20

# Must see an obstacle for this many consecutive frames before APPROACH -> AVOID.
MIN_OBSTACLE_FRAMES = 2

# Must be clear for this many consecutive frames before AVOID -> APPROACH.
MIN_CLEAR_FRAMES = 5

# Minimum time (seconds) the FSM must stay in a state before any transition.
# Prevents rapid flapping between APPROACH and AVOID on the obstacle boundary.
MIN_DWELL_TIME_S = 0.5

# ---------------------------------------------------------------------------
# Approach / steering
# ---------------------------------------------------------------------------
# Normalized horizontal-error deadband. If |error| < this, NAO walks straight;
# otherwise it stops and turns toward the ball.
HEADING_DEADBAND = 0.15

# If |error| crosses this value we pick the larger (60 deg) turn motion
# instead of the smaller (40 deg) one.
BIG_TURN_ERROR = 0.55

# Proportional gain — reserved for a future continuous-steering implementation
# (e.g. if you replace motion files with joint-level gait control).
KP_TURN = 1.0

# Distance (meters) at which NAO is considered "at the ball".
# Sonar alone is ambiguous (obstacles also trigger), so we combine it
# with a vision check: the ball must be a reasonable size in the frame.
ARRIVAL_DISTANCE_M = 0.35

# Minimum ball pixel-area to count as "ball is close in view".
# Ball was stable at ~2100px during approach; we want a clear bump above that.
ARRIVAL_MIN_AREA_PX = 5000

# Kept for backward compatibility; no longer used.
ARRIVAL_AREA_FRACTION = 0.25

# ---------------------------------------------------------------------------
# Obstacle avoidance
# ---------------------------------------------------------------------------
# Sonar distance (meters) below which an obstacle is considered "in front".
# NAO sonars typically report 0.25–2.55 m; < ~0.6 m means you should react.
OBSTACLE_THRESHOLD_M = 0.55

# Hysteresis — you need MORE clearance than OBSTACLE_THRESHOLD to leave AVOID.
OBSTACLE_CLEAR_THRESHOLD_M = 0.80

# ---------------------------------------------------------------------------
# Debug
# ---------------------------------------------------------------------------
DEBUG_LOG_EVERY_N_TICKS = 10       # throttle console prints
ENABLE_CAMERA_OVERLAY   = True     # draw detected centroid via Display (optional)
