def constrained_bounds(left, right, center, half_lane=1.75):
    """Allow up to 0.5 m route alignment error within measured road bounds."""
    # Leave room for one feasible center on a 25 cm lattice, even if
    # the navigation prior is slightly displaced from the visible lane.
    minimum = 2 * 1.15 + .25
    if right - left >= minimum:
        low = left + minimum - half_lane
        high = right - minimum + half_lane
        center += max(-.5, min(.5, max(low, min(center, high)) - center))
    return max(left, center - half_lane), min(right, center + half_lane)
