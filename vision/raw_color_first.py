"""Stateless pending-colour protocol and shared top-face candidate search."""
from material_circle_fast import target_circles


def pending_colours(command):
    if len(command) != 3 or not command.startswith('&') or any(c not in '0123456789abcdefABCDEF' for c in command[1:]):
        raise ValueError('RAW MASK INVALID')
    try:
        mask = int(command[1:], 16)
    except ValueError:
        raise ValueError('RAW MASK INVALID')
    if not 1 <= mask <= 63:
        raise ValueError('RAW MASK INVALID')
    return tuple(str(c) for c in range(1, 7) if mask & (1 << (c-1)))


def pending_circles(frame, colours, detector, mask_fn, radius, previous,
                    tracked_colour, missed):
    # One full-frame candidate pass for all pending colours. Once a candidate
    # is locked, reuse the existing fast local search on the next frame.
    if previous is not None and tracked_colour is not None and not (missed and missed % 4 == 0):
        rows = target_circles(frame, tracked_colour, detector, mask_fn, radius, previous)
    else:
        rows = detector(frame, radius, allow_black='5' in colours, hough_param2=15, target_color=colours)
    return [row for row in rows if str(row['color']) in colours]
