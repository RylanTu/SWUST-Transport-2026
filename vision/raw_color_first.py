"""Pending-colour protocol and request-local top-face candidate search."""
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
                    tracked_colour, missed, search_state=None):
    kwargs=dict(allow_black='5' in colours,hough_param2=15,target_color=colours)
    # Keep full-frame recovery for this colour until confirmation completes.
    # State belongs to one request; release it on lost tracking/colour change.
    if search_state is not None:
        if (previous is None or missed>=2 or tracked_colour not in colours or
                tracked_colour not in search_state.get('full_colours',())):
            search_state.clear()
        if search_state.get('full_colours'):
            rows=detector(frame,radius,**kwargs)
            return [row for row in rows if str(row['color']) in colours]
    # Cropping can change Hough seeds on a weak edge. Recover in this same
    # frame, otherwise full-search success/local-search failure can alternate
    # forever and prevent the two consecutive confirmations.
    if previous is not None and tracked_colour in colours and missed<2:
        rows=target_circles(frame,tracked_colour,detector,mask_fn,radius,previous)
        if not rows:
            rows=detector(frame,radius,**kwargs)
            if rows and search_state is not None:
                search_state['full_colours']=tuple(str(row['color']) for row in rows)
    else:
        if missed:
            rows=detector(frame,radius,**kwargs)
        else:
            rows=detector(frame,radius,fast_search=True,**kwargs)
            rows=[row for row in rows if str(row['color']) in colours]
            if not rows:
                rows=detector(frame,radius,**kwargs)
    return [row for row in rows if str(row['color']) in colours]
