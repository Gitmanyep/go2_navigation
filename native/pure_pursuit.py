"""Body-frame pursuit proposals. Only the full footprint check can accept one."""
import math
import time

import numpy as np


def pursuit_geometry(forward, left, vmax, wmax, horizon):
    """Return bearing, signed curvature and a speed respecting both limits."""
    distance = math.hypot(forward, left)
    if not math.isfinite(distance) or distance < 1e-6:
        return 0., 0., 0.
    angle = math.atan2(left, forward)
    if forward <= 0.:
        return angle, 0., 0.
    curvature = 2. * left / (distance * distance)
    speed = min(vmax, distance / horizon, wmax / max(abs(curvature), 1e-9))
    return angle, curvature, speed


def _rank_arcs(settings, path, position, yaw, hazards):
    # Parameterize the route from the measured centre, not the centre of its
    # containing cell. Do not follow a later branch of a hairpin by proximity.
    c, s = math.cos(yaw), math.sin(yaw)
    world = np.asarray(path, dtype=float)[:, :2].copy()
    world[0] = position
    body = (world - position) @ np.array([[c, -s], [s, c]])
    lengths = np.r_[0., np.cumsum(np.linalg.norm(np.diff(body, axis=0), axis=1))]
    horizon = settings['sweep_horizon_s']
    vmax, wmax = settings['candidate_max_speed_mps'], settings['candidate_max_yaw_rps']
    ahead = min(float(lengths[-1]), .70)
    x, y = (float(np.interp(ahead, lengths, col)) for col in body.T)
    angle, k, speed = pursuit_geometry(x, y, vmax, wmax, horizon)
    info = dict(lookahead_m=ahead, target_xy=(position + [c*x-s*y, s*x+c*y]).tolist(),
                curvature=k, bearing_rad=angle)
    if speed == 0.:
        return info, []

    # Use different curvatures as well as shorter advances on the same arc.
    # Keep offsets relative to the reference, including at the yaw-rate limit.
    proposed = []
    for name, bend, scale in (('pursuit',k,1.), ('left',k+1.,.8), ('right',k-1.,.8),
                              ('slow',k,.4), ('tight_left',k+2.,.5), ('tight_right',k-2.,.5)):
        v = min(speed*scale, wmax/max(abs(bend), 1e-9))
        w = max(-wmax, min(wmax, v*bend))
        proposed.append((name, v, w))

    # Rank before expensive sweeps. Centre-to-hazard distance is a preference
    # only, never a collision test. Compare the endpoint with the path at the
    # same travelled distance and require progress towards the pursuit point.
    v, w = np.asarray([p[1:] for p in proposed]).T
    travel = v*horizon
    theta = w*horizon
    ex = travel*np.sinc(theta/np.pi)
    ey = travel*.5*theta*np.sinc(theta/(2*np.pi))**2
    progress = math.hypot(x,y) - np.hypot(x-ex, y-ey)
    tracking = np.hypot(ex-np.interp(travel,lengths,body[:,0]),
                        ey-np.interp(travel,lengths,body[:,1]))
    cost = tracking + .08*np.abs(theta-k*travel) - progress
    if len(hazards):
        hx, hy = (hazards-position).T
        # Only nearby evidence can affect the capped clearance preference.
        near = np.hypot(hx,hy) <= vmax*horizon+.65
        if near.any():
            dx = (c*ex-s*ey)[:,None]-hx[near]
            dy = (s*ex+c*ey)[:,None]-hy[near]
            cost += .35*np.maximum(0., .65-np.sqrt(np.min(dx*dx+dy*dy,axis=1)))
    order = np.argsort(cost, kind='stable')
    return info, [proposed[i] for i in order if progress[i] > 0.]


def select_arc(settings, path, position, yaw, hazards, evaluate):
    """Sweep in cost order, return the best fully checked result or a failure."""
    started = time.monotonic()
    info, options = _rank_arcs(settings, path, position, yaw, hazards)
    angle = info['bearing_rad']
    if abs(angle) > math.radians(10):
        wmax = settings['candidate_max_yaw_rps']
        options.append(('rotate', 0., max(-wmax, min(wmax, 1.6*angle))))
    return _check_ranked(options, info, evaluate, started + settings['planning_budget_s'])


def _check_ranked(options, info, evaluate, deadline):
    angle = info['bearing_rad']
    attempts = []
    info.update(attempts=attempts, selected=None, proposals=len(options))
    first = None
    for name, speed, rate in options:
        if attempts and time.monotonic() >= deadline:
            info['budget_exhausted'] = True
            break
        sweep, visual = evaluate(speed, rate, angle)
        hit = sweep['first_block']
        attempts.append(dict(name=name, twist=[speed, rate], state=sweep['state'],
                             block=hit['kind'] if hit else None))
        if first is None:
            first = sweep, visual
        if (sweep['state'] == 'clear' and hit is None
                and sweep['requested_candidate'] == [speed, rate]):
            info['selected'] = name
            return sweep, visual, info
        # Do not evade a current overlap by trying a different sampling pad.
        if sweep['state'] == 'clear':
            # Even inconsistent check results must never become a command.
            return dict(state='invalid_check', first_block=None), None, info
        if hit is None or hit['sample_s'] <= 0:
            break
    if first is None:
        return dict(state='no_progress',first_block=None), None, info
    return first[0], first[1], info
