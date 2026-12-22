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


def _balance_cost(left, right):
    # One missing side is not proof of an open corridor.
    paired = np.isfinite(left) & np.isfinite(right)
    delta = np.where(paired,left,0.) - np.where(paired,right,0.)
    return .6*np.minimum(.20,abs(delta)*.5)


def _side_gaps(forward, left, half_length, half_width, padding):
    # Signed lateral gaps to projected hazard squares beside the body.
    # These are ranking/diagnostic values, never a collision certificate.
    beside = (abs(forward)<=half_length+padding) & (abs(left)<=1.)
    def gap(mask):
        return np.min(np.where(beside & mask,abs(left),np.inf),axis=-1,
                      initial=np.inf)-half_width-padding
    return gap(left>=0.),gap(left<=0.)


def _rank_arcs(settings, path, position, yaw, hazards, voxel_size=None):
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
    resolution = settings['grid_resolution_m']
    half_cell = .5*(resolution+(settings['voxel_size_m'] if voxel_size is None else voxel_size))
    half_length = settings['robot_length_m']*.5
    half_width = settings['robot_width_m']*.5
    hx,hy = (np.asarray(hazards).reshape(-1,2)-position).T
    forward,left = c*hx+s*hy, c*hy-s*hx
    l0,r0 = _side_gaps(forward,left,half_length,half_width,half_cell*(abs(c)+abs(s)))
    info['left_gap_m'],info['right_gap_m'] = [float(g) if np.isfinite(g) else None for g in (l0,r0)]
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

    # More speed choices on either side, plus a straight alternative.
    # Never exceed the approach speed or the angular rate bound.
    seen = {(round(v,6),round(w,6)) for _,v,w in proposed}
    for tag,scale in (('medium',.65),('creep',.3)):
        for label,bend in (('follow',k),('left',k+1.),('right',k-1.),
                           ('tight_left',k+2.),('tight_right',k-2.),('straight',0.)):
            v = min(speed*scale,wmax/max(abs(bend),1e-9))
            w = max(-wmax,min(wmax,v*bend))
            pair = round(v,6),round(w,6)
            if pair not in seen:
                proposed.append((tag+'_'+label,v,w))
                seen.add(pair)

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
        # Only nearby evidence can affect the capped clearance preference.
        near = np.hypot(hx,hy) <= vmax*horizon+.65
        if near.any():
            dx = (c*ex-s*ey)[:,None]-hx[near]
            dy = (s*ex+c*ey)[:,None]-hy[near]
            cost += .35*np.maximum(0., .65-np.sqrt(np.min(dx*dx+dy*dy,axis=1)))
        # Compare identical longitudinal neighbourhoods at predicted
        # endpoints; account for the turning rectangle's lateral extent.
        near_sides = (abs(forward)<=half_length+vmax*horizon+half_cell*math.sqrt(2.)) & (abs(left)<=1.2)
        if near_sides.any():
            extent = half_width*abs(np.cos(theta))+half_length*abs(np.sin(theta))
            lg,rg = _side_gaps(forward[near_sides]-ex[:,None],left[near_sides]-ey[:,None],
                               half_length,extent,half_cell*(abs(c)+abs(s)))
            paired = np.isfinite(lg) & np.isfinite(rg)
            cost += _balance_cost(lg,rg) + .25*np.where(paired,np.maximum(0.,.10-np.minimum(lg,rg)),0.)
            info['arc_gaps_m'] = {p[0]:[round(float(l),4),round(float(r),4)]
                                  for p,l,r in zip(proposed,lg,rg) if np.isfinite(l) and np.isfinite(r)}
    order = np.argsort(cost, kind='stable')
    return info, [proposed[i] for i in order if progress[i] > 0.]


def select_arc(settings, path, position, yaw, hazards, evaluate, *, voxel_size=None, centre_block=None):
    """Sweep in cost order, return the best fully checked result or a failure."""
    started = time.monotonic()
    info, options = _rank_arcs(settings, path, position, yaw, hazards, voxel_size)
    angle = info['bearing_rad']
    if abs(angle) > math.radians(10):
        wmax = settings['candidate_max_yaw_rps']
        options.append(('rotate', 0., max(-wmax, min(wmax, 1.6*angle))))
    return _check_ranked(options, info, evaluate, started + settings['planning_budget_s'],centre_block)


def _check_ranked(options, info, evaluate, deadline, centre_block=None):
    angle = info['bearing_rad']
    attempts = []
    info.update(attempts=attempts, selected=None, proposals=len(options))
    first = None
    for name, speed, rate in options:
        if attempts and time.monotonic() >= deadline:
            info['budget_exhausted'] = True
            break
        if centre_block is not None:
            cell = centre_block(speed,rate)
            if cell is not None:
                attempts.append(dict(name=name,twist=[speed,rate],state='arc_blocked',
                                     block='grid',cell=cell))
                continue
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
