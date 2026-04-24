from __future__ import annotations

import numpy as np

import config


class BallDetection:
    """Structured result of one perception frame."""
    __slots__ = ("found", "cx", "cy", "area_px", "confidence", "area_fraction")

    def __init__(self, found: bool, cx: float, cy: float,
                 area_px: int, confidence: float, area_fraction: float):
        self.found = found
        self.cx = cx                     # image x of centroid (px)
        self.cy = cy                     # image y of centroid (px)
        self.area_px = area_px           # raw mask pixel count
        self.confidence = confidence     # mask_px / (W*H), in [0,1]
        self.area_fraction = area_fraction  # same as confidence, kept for clarity

    def __repr__(self) -> str:
        if not self.found:
            return f"BallDetection(found=False, area_px={self.area_px})"
        return (f"BallDetection(found=True, cx={self.cx:.1f}, cy={self.cy:.1f}, "
                f"area_px={self.area_px}, conf={self.confidence:.4f})")


class Perception:
    """Single-colour ball detector. Instantiate once per camera."""

    def __init__(self, camera, color: str = None):
        self.camera = camera
        self.width = camera.getWidth()
        self.height = camera.getHeight()
        self.total_px = self.width * self.height
        self.set_color(color or config.BALL_COLOR)

    def set_color(self, color: str) -> None:
        """Select the ball colour at runtime (debugging aid)."""
        if color not in config.COLOR_THRESHOLDS:
            raise ValueError(f"Unknown ball colour: {color!r}")
        self.color = color
        t = config.COLOR_THRESHOLDS[color]
        self._rmin, self._gmin, self._bmin = t["min"]
        self._rmax, self._gmax, self._bmax = t["max"]


    def detect(self) -> BallDetection:
        """
        Run one frame of segmentation. Always returns a BallDetection:
        check `.found` to know whether the detection is valid.
        """
        raw = self.camera.getImage()
        if raw is None:
            # First tick after enable(); camera has no frame yet.
            return BallDetection(False, 0.0, 0.0, 0, 0.0, 0.0)

        # Webots delivers BGRA, 8-bit per channel, row-major.
        arr = np.frombuffer(raw, dtype=np.uint8).reshape(
            (self.height, self.width, 4))
        b = arr[:, :, 0]
        g = arr[:, :, 1]
        r = arr[:, :, 2]

        mask = (
            (r >= self._rmin) & (r <= self._rmax) &
            (g >= self._gmin) & (g <= self._gmax) &
            (b >= self._bmin) & (b <= self._bmax)
        )
        area_px = int(mask.sum())

        if area_px < config.MIN_BALL_PIXELS:
            return BallDetection(False, 0.0, 0.0, area_px, 0.0, 0.0)

        # Centroid of the mask.  np.where is O(N) which is fine at
        # 160x120 or 320x240 camera resolutions.
        ys, xs = np.where(mask)
        cx = float(xs.mean())
        cy = float(ys.mean())

        area_fraction = area_px / self.total_px
        confidence = area_fraction  # proxy; we could fold in compactness here

        return BallDetection(True, cx, cy, area_px, confidence, area_fraction)


    def heading_error(self, det: BallDetection) -> float:
        """
        Normalised horizontal offset of the ball from the image centre,
        in [-1, 1]. Negative = ball is left of centre, positive = right.
        """
        if not det.found:
            return 0.0
        half = self.width * 0.5
        return (det.cx - half) / half
