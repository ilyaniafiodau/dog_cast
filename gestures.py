"""Rule-based hand gesture classifier on MediaPipe's 21 hand landmarks."""
import math

POINT, FIST, THUMBS_UP, THUMBS_DOWN, NONE = "POINT", "FIST", "THUMBS_UP", "THUMBS_DOWN", "NONE"


def _d(a, b):
    return math.hypot(a.x - b.x, a.y - b.y)


def straight_finger(world, pip):
    """Use the 3D joints when the finger points along the camera's line of sight."""
    adjacent = (world[pip - 1], world[pip], world[pip + 1], world[pip + 2])
    segments = [(b.x - a.x, b.y - a.y, b.z - a.z) for a, b in zip(adjacent, adjacent[1:])]
    for a, b in zip(segments, segments[1:]):
        lengths = math.hypot(*a) * math.hypot(*b)
        if lengths <= 1e-10 or sum(x * y for x, y in zip(a, b)) < 0.80 * lengths:
            return False
    return True


def classify(lm, world=None):
    """Classify a hand, using world landmarks as a fallback for a foreshortened point."""
    wrist = lm[0]
    size = _d(wrist, lm[9]) or 1e-6  # wrist -> middle-finger knuckle

    def extended(tip, pip):  # finger straight: tip farther from wrist than its middle joint
        return _d(lm[tip], wrist) > _d(lm[pip], wrist) * 1.15

    index, middle, ring, pinky = (extended(8, 6), extended(12, 10),
                                  extended(16, 14), extended(20, 18))
    if index and not (middle or ring or pinky):
        return POINT
    curled = not (index or middle or ring or pinky)
    if curled:
        tip, joint, index_knuckle = lm[4], lm[3], lm[5]
        thumb_extended = (_d(tip, lm[17]) > 1.1 * _d(joint, lm[17])
                          and _d(tip, index_knuckle) > 0.5 * size)
        if thumb_extended:
            if tip.y < joint.y < index_knuckle.y and tip.y < wrist.y - 0.8 * size:
                return THUMBS_UP
            if (tip.y - joint.y > abs(tip.x - joint.x)
                    and tip.y > index_knuckle.y and tip.y > wrist.y + 0.8 * size):
                return THUMBS_DOWN
    if world and straight_finger(world, 6) and not any(
            straight_finger(world, pip) for pip in (10, 14, 18)):
        return POINT
    return FIST if curled else NONE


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
