"""Screen-space placement for the three spectrum peak annotations."""
from __future__ import annotations


def place_peak_label(px, py, w, h, bounds, occupied):
    """Return top-left scene coordinates, or None if no legible location fits.

    bounds and occupied are (left, top, right, bottom) rectangles. Prefer a
    label next to its own marker, then search a few neighboring positions.
    """
    left, top, right, bottom = bounds
    if w <= 0 or h <= 0 or w > right-left or h > bottom-top:
        return None

    def candidate(x, y):
        x = min(max(left, x), right-w)
        y = min(max(top, y), bottom-h)
        if any(x < r and x+w > l and y < b and y+h > t
               for l, t, r, b in occupied):
            return None
        return x, y

    gap = 10
    for extra in (0, h+5, 2*h+10):
        for x, y in ((px+gap, py-h-gap-extra),
                     (px-w-gap, py-h-gap-extra),
                     (px+gap, py+gap+extra),
                     (px-w-gap, py+gap+extra),
                     (px-w/2, py-h-gap-extra),
                     (px-w/2, py+gap+extra),
                     (px+gap+extra, py-h/2),
                     (px-w-gap-extra, py-h/2)):
            result = candidate(x, y)
            if result is not None:
                return result
    # Grid search only if all nearby positions collide. Prefer closest spot.
    candidates = []
    for i in range(9):
        for j in range(9):
            result = candidate(left+(right-left-w)*i/8, top+(bottom-top-h)*j/8)
            if result is not None:
                x, y = result
                candidates.append(((x+w/2-px)**2+(y+h/2-py)**2, result))
    return min(candidates)[1] if candidates else None
