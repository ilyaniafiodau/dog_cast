"""Rule-based hand gesture classifier on MediaPipe's 21 hand landmarks."""
import math

POINT, FIST, FOUR_FINGERS, THUMBS_UP, NONE = "POINT", "FIST", "FOUR_FINGERS", "THUMBS_UP", "NONE"


def _d(a, b):
    return math.hypot(a.x - b.x, a.y - b.y)


def classify(lm):
    """Return one gesture name for a list of 21 normalized landmarks."""
    wrist = lm[0]
    size = _d(wrist, lm[9]) or 1e-6  # wrist -> middle-finger knuckle

    def extended(tip, pip):  # finger straight: tip farther from wrist than its middle joint
        return _d(lm[tip], wrist) > _d(lm[pip], wrist) * 1.15

    index, middle, ring, pinky = (extended(8, 6), extended(12, 10),
                                  extended(16, 14), extended(20, 18))
    if index and middle and ring and pinky:
        thumb_tucked = (_d(lm[4], lm[17]) < 0.95 * _d(lm[3], lm[17])
                        and _d(lm[4], lm[9]) < 0.85 * size)
        return FOUR_FINGERS if thumb_tucked else NONE
    if index and not (middle or ring or pinky):
        return POINT
    if not (index or middle or ring or pinky):
        thumb_extended = (_d(lm[4], lm[17]) > 1.1 * _d(lm[3], lm[17])
                          and _d(lm[4], lm[5]) > 0.5 * size)
        if thumb_extended and lm[4].y < lm[3].y < lm[5].y and lm[4].y < wrist.y - 0.8 * size:
            return THUMBS_UP
        return FIST
    return NONE


class GestureTracker:
    """Debounces raw per-frame gestures and reports transitions."""

    def __init__(self, hold_frames=3):
        self.hold, self.current, self.candidate, self.count = hold_frames, NONE, NONE, 0

    def update(self, raw):
        """Feed one raw gesture. Returns (stable_gesture, entered: bool)."""
        if raw == self.candidate:
            self.count += 1
        else:
            self.candidate, self.count = raw, 1
        if self.candidate != self.current and self.count >= self.hold:
            self.current = self.candidate
            return self.current, True
        return self.current, False
