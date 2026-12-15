"""Local, constant-twist rectangle check for the flat native path preview."""
import math

import numpy as np

from navigation.core import integrate_twist


def sweep_schedule(speed, rate, error, horizon, radius, resolution):
    """Bound the distance any body point can move between adjacent samples."""
    duration = abs(error / rate) if speed == 0 and rate != 0 else horizon
    travel = duration * (abs(speed) + radius * abs(rate))
    # Sample both endpoints. Every instant is within half a step of a sample.
    steps = max(1, math.ceil(travel / (resolution * .5)),
                math.ceil(abs(rate) * duration / math.radians(5)))
    return duration, steps, travel / (2 * steps)


def _overlap(dx, dy, c, s, length, width, half_cell, padding):
    """Separating axes of an oriented rectangle and an axis-aligned square.

    Expand the projections by a disk covering motion between samples. The
    inputs length and width are half extents. Touching counts as overlap.
    """
    a, b = abs(c), abs(s)
    on_body = half_cell * (a + b) + padding
    return ((np.abs(dx) <= length*a + width*b + half_cell + padding) &
            (np.abs(dy) <= length*b + width*a + half_cell + padding) &
            (np.abs(dx*c + dy*s) <= length + on_body) &
            (np.abs(dy*c - dx*s) <= width + on_body))


def initial_body_overlap(settings, dx, dy, yaw):
    """Cells touched at the measured pose, without motion or hazard padding."""
    return _overlap(dx, dy, math.cos(yaw), math.sin(yaw),
                    settings['robot_length_m']/2, settings['robot_width_m']/2,
                    settings['grid_resolution_m']/2, 0.)


def refinement_tiers(settings, dx, dy, yaw, voxel_size):
    """Budget ordering only. Bound all forward arcs before a path exists."""
    c, s = math.cos(yaw), math.sin(yaw)
    length, width = settings['robot_length_m']/2, settings['robot_width_m']/2
    half = settings['grid_resolution_m']/2
    # sweep_schedule limits travel to half a cell per step.
    pad = half/2
    body = _overlap(dx, dy, c, s, length, width, half, pad)
    radius = (math.hypot(length, width) + pad + settings['collision_margin_m']
              + math.sqrt(2)*(half+voxel_size/2))
    travel = settings['candidate_max_speed_mps']*settings['sweep_horizon_s']
    turn = settings['candidate_max_yaw_rps']*settings['sweep_horizon_s']
    # |sin(wt)| <= |wt| bounds lateral travel; rotations stay in the disk.
    sweep = np.hypot(dx,dy) <= radius+travel
    if turn <= math.pi/2:
        sweep &= (dx*c+dy*s >= -radius) & (np.abs(dy*c-dx*s) <= radius+travel*turn/2)
    return np.where(body, 0, np.where(sweep, 1, 2))


def check_sweep(settings, position, yaw, speed, rate, error, voxel_size, *,
                xy, inside, ground, obstacle, low, unresolved, declared):
    """Check the next candidate against raw evidence, never the inflated A* grid.

    Return a JSON summary and separate RViz geometry. The departure exception
    is fixed in world cells and never suppresses hazards or the map boundary.
    """
    length = settings['robot_length_m'] / 2
    width = settings['robot_width_m'] / 2
    radius = math.hypot(length, width)
    res = settings['grid_resolution_m']
    margin = settings['collision_margin_m']
    duration, steps, pad = sweep_schedule(
        speed, rate, error, settings['sweep_horizon_s'], radius, res)
    result = dict(state='blocked', mode='rotate' if speed == 0 else 'arc' if rate else 'straight',
                  duration_s=duration, samples_checked=0, first_block=None,
                  requested_candidate=[speed, rate], sample_padding_m=pad)
    visual = dict(outlines=[], cells=[])
    if steps > 256:
        result['state'] = 'sample_limit'
        return result, visual

    # Only test cells that could intersect the swept volume. One virtual
    # outer ring represents the unobserved space beyond the allocated grid.
    half_cell = res / 2
    hazard_half = half_cell + voxel_size / 2
    reach = abs(speed)*duration + radius + pad + margin + math.sqrt(2)*hazard_half
    origin = xy[0, 0] - half_cell
    h, w = inside.shape
    x0, y0 = np.floor((position-reach-origin)/res).astype(int)
    x1, y1 = np.floor((position+reach-origin)/res).astype(int)
    rows, cols = np.mgrid[max(-1,y0):min(h,y1)+1, max(-1,x0):min(w,x1)+1]
    rows, cols = rows.ravel(), cols.ravel()
    centres = origin + (np.column_stack((cols, rows)) + .5)*res
    idx = (rows.clip(0,h-1), cols.clip(0,w-1))
    outside = (rows<0) | (rows>=h) | (cols<0) | (cols>=w) | ~inside[idx]
    unknown = ~(ground[idx] | declared[idx])
    evidence = [('obstacle', obstacle[idx]), ('low_return', low[idx]),
                ('unresolved', unresolved[idx])]
    swept = np.zeros(len(rows), dtype=bool)
    corners = np.array([[length,width], [length,-width], [-length,-width], [-length,width]])
    for i in range(steps+1):
        t = duration*i/steps
        centre, angle = integrate_twist(position, yaw, speed, rate, t)
        c, s = math.cos(angle), math.sin(angle)
        dx, dy = (centres-centre).T
        body = _overlap(dx, dy, c, s, length, width, half_cell, pad)
        hazards = _overlap(dx, dy, c, s, length, width, hazard_half, pad+margin)
        border = _overlap(dx, dy, c, s, length, width, half_cell, pad+margin)
        swept |= body
        result['samples_checked'] = i+1
        visual['outlines'].append(corners @ np.array([[c,s],[-s,c]]) + centre)
        checks = [(kind, hazards & mask & ~outside) for kind,mask in evidence]
        checks.extend([('outside', border & outside), ('unknown', body & unknown & ~outside)])
        for kind, hits in checks:
            if hits.any():
                nearby = np.flatnonzero(hits)
                j = nearby[np.argmin(dx[nearby]**2 + dy[nearby]**2)]
                # Use the exact grid centre used for the declaration mask.
                # The virtual outer ring has no corresponding map cell.
                cell = centres[j] if outside[j] else xy[rows[j], cols[j]]
                result['first_block'] = dict(kind=kind, sample_s=t, yaw_rad=angle,
                                             centre_xy=centre.tolist(), cell_xy=cell.tolist(),
                                             declared=bool(not outside[j] and declared[rows[j],cols[j]]))
                break
        if result['first_block'] is not None:
            break
    else:
        result['state'] = 'clear'
    visual['cells'] = centres[swept]
    return result, visual
