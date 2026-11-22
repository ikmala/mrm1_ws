"""Conservative validation of growing medium inside an observed grow bag.

Distances are metres. Unknown geometry yields no soil points; soil is never
inferred from fabric colour or a virtual bag projected from another tilt.
"""
import numpy as np

SOIL_VALIDATION = 'observed_bag_opening_v1'


def soil_inside_bag(points, bag_points, ground, observed=True):
    """Return accepted point mask and auditable geometry diagnostics.

    Limits cover the current greenhouse bags (rim 8..50 cm above floor).
    These are rejection bounds, not measured dimensions or a calibration.
    """
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    bag = np.asarray(bag_points, dtype=float).reshape(-1, 3)
    empty = np.zeros(len(points), dtype=bool)
    report = {'validation': SOIL_VALIDATION, 'candidate_points': len(points),
              'accepted_points': 0}

    def reject(reason):
        return empty, dict(report, reason=reason)

    if not observed:
        return reject('no_observed_bag')
    if ground is None:
        return reject('no_ground_plane')
    bag = bag[np.isfinite(bag).all(axis=1)]
    if len(bag) < 40:
        return reject('insufficient_bag_geometry')
    normal, offset = np.asarray(ground[0], dtype=float), float(ground[1])
    norm = np.linalg.norm(normal)
    if not np.isfinite(norm) or norm < 0.5 or not np.isfinite(offset):
        return reject('invalid_ground_plane')
    normal, offset = normal / norm, offset / norm
    # Optical +Z points forward: a downward camera has normal_up.z < 0.
    if normal[2] > -0.08:
        return reject('opening_not_viewed_from_above')
    forward = np.array([0., 0., 1.]) - normal[2] * normal
    forward /= np.linalg.norm(forward)
    lateral = np.cross(normal, forward)
    bag_h = bag @ normal + offset
    rim = float(np.percentile(bag_h, 95))
    if not 0.08 <= rim <= 0.50:
        return reject('implausible_bag_rim')
    if np.percentile(bag_h, 95) - np.percentile(bag_h, 5) < 0.06:
        return reject('bag_wall_not_observed')
    # Use the sidewall to estimate the horizontal footprint, independently
    # of the soil prediction. Keep an inset from the outer fabric boundary.
    wall = bag[(bag_h > max(0.02, rim - 0.22)) & (bag_h < rim)]
    if len(wall) < 30:
        return reject('insufficient_bag_wall')
    lo, hi = np.percentile(wall @ lateral, [5, 95])
    radius = float((hi - lo) / 2)
    if not 0.04 <= radius <= 0.25:
        return reject('implausible_bag_width')
    front = float(np.percentile(wall @ forward, 10))
    centre_lateral, centre_forward = float((lo + hi) / 2), front + radius
    height = points @ normal + offset
    ellipse = ((points @ lateral - centre_lateral) / (radius * 0.90)) ** 2 + \
              ((points @ forward - centre_forward) / (radius * 0.95)) ** 2
    keep = (np.isfinite(points).all(axis=1) & (ellipse <= 1) &
            (height >= max(0.06, rim - 0.10)) & (height <= rim + 0.015))
    report.update(rim_height_m=round(rim, 4), bag_radius_m=round(radius, 4))
    if keep.sum() < 12:
        return reject('no_medium_inside_opening')
    # A locally near-horizontal surface; vertical fabric and isolated depth
    # outliers must not become growing medium.
    surface = float(np.median(height[keep]))
    keep &= np.abs(height - surface) <= 0.025
    if keep.sum() < 12:
        return reject('insufficient_surface_support')
    report.update(accepted_points=int(keep.sum()), surface_height_m=round(surface, 4),
                  reason='accepted')
    return keep, report
