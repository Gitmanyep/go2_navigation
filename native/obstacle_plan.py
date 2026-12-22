"""Local ground and obstacle PATH PREVIEW. No terrain rating or actuation.

Ground candidates and collision evidence are independent. An occupied voxel
snapshot cannot certify free space, support strength or individual return ages.
"""
from collections import deque
from copy import copy
from dataclasses import dataclass
import heapq
import math
import time
import zlib
import numpy as np
from scipy.ndimage import distance_transform_edt, binary_dilation, label, maximum_filter
from scipy.spatial.transform import Rotation
from navigation.core import integrate_twist
from control.plan_link import LOCAL_MAX_FORWARD, MAX_AGE
from native.deskewed import Deskewed
from native.pure_pursuit import select_arc
from native.footprint_sweep import check_sweep, initial_body_overlap
from native.local_ground import (estimate as estimate_ground, nearby_floor,
                                 refinement_rejection, refinement_status)

class StreamLease:
    """Bound receipt age and later backlog without changing the source epoch."""
    def __init__(self, timeout):
        self.timeout=timeout; self.anchor=None; self.last=None
        self.deadline=-math.inf; self.restart_required=False
    def observe(self, stamp, frame, mono):
        if self.restart_required:
            raise ValueError('source_jump_restart_required')
        if not np.isfinite([stamp,mono]).all() or stamp<=0:
            self.invalidate(); raise ValueError('invalid_source_stamp')
        if self.anchor is None:self.anchor=(stamp,mono,frame)
        lag=self.anchor[0]+mono-self.anchor[1]-stamp
        if frame!=self.anchor[2] or lag<-.2 or (self.last is not None and stamp<self.last):
            self.restart_required=True; self.invalidate(); raise ValueError('source_jump_restart_required')
        if (self.last is not None and stamp==self.last) or lag>.6:
            self.invalidate(); raise ValueError('source_repeated_or_backlogged')
        self.last=stamp; self.deadline=mono+self.timeout-max(0.,lag)
    def invalidate(self, reason=None):self.deadline=-math.inf
    def valid(self, mono):return mono<=self.deadline



def _departure_eligible(value, declared, inside, edge_distance, reach):
    return declared & inside & (value == 50) & (edge_distance > reach)


def clearance_departure(grid, start, declared, inside, resolution, reach):
    """Allow only the connected clearance under the declared starting body."""
    x,y = start
    if not (0 <= x < grid.shape[1] and 0 <= y < grid.shape[0]):
        return None
    if not declared[y,x] or grid[y,x] != 50:
        return None
    # Map-edge clearance is never waived, including the outer array edge.
    edge_distance = distance_transform_edt(np.pad(inside,1))[1:-1,1:-1]*resolution
    eligible = _departure_eligible(grid, declared, inside, edge_distance, reach)
    if not eligible[y,x]:
        return None
    components, _ = label(eligible)
    return components == components[y,x]


def _soft_penalty(distance, local_peak, settings):
    """Dimensionless cost above unit travel. Both terms vanish in open space."""
    capped = np.minimum(distance, settings['edt_soft_range_m'])
    near = 1. - capped / settings['edt_soft_range_m']
    peak = np.minimum(local_peak, settings['edt_soft_range_m'])
    deficit = np.clip((peak - capped) / settings['edt_center_radius_m'], 0., 1.)
    return settings['edt_clearance_weight'] * near**2 + settings['edt_center_weight'] * deficit


def route_cost_field(blocked, grid, settings):
    """EDT to the nearest excluded cell centre, not physical body clearance.

    Use the original inflated mask, including the map boundary. Unknown ground
    stays excluded by A*, but holes in coverage are not additional walls.
    Only usable cells can form a nearby clearance ridge.
    """
    res = settings['grid_resolution_m']
    distance = distance_transform_edt(np.pad(~blocked, 1))[1:-1,1:-1]*res
    radius = settings['edt_center_radius_m']
    k = math.ceil(radius/res)
    y,x = np.ogrid[-k:k+1,-k:k+1]
    disk = (x*x+y*y)*res**2 <= radius**2 + 1e-12
    usable = np.where(grid == 0, distance, 0.)
    peak = maximum_filter(usable, footprint=disk, mode='constant', cval=0.)
    return distance, _soft_penalty(distance, peak, settings)


def _direction_cost(lateral_m, weight):
    # Saturate beyond half a metre. A necessary detour stays affordable.
    return weight * np.minimum(np.abs(lateral_m) / .50, 1.)


def route_metrics(route, penalty, res):
    """Integrate the same endpoint costs as A*, in metre equivalents."""
    if not route:
        return None
    cells = np.asarray(route,dtype=int)
    prices = penalty[cells[:,1],cells[:,0]]
    steps = np.linalg.norm(np.diff(cells,axis=0),axis=1)*res
    return dict(length_m=round(float(steps.sum()),4),
                cost_m=round(float(steps @ (1.+.5*(prices[:-1]+prices[1:]))),4))


def _midline_shift(left, right):
    """Signed displacement from a route cell towards the middle of two sides."""
    return np.where(np.isfinite(left) & np.isfinite(right),
                    (np.where(np.isfinite(left),left,0.)-np.where(np.isfinite(right),right,0.))*.5,
                    0.)


def center_route(route, grid, hazards, res):
    """Small lateral moves within the chosen channel. Never search a new passage."""
    if len(route)<4 or res>.20:
        return route
    cells = np.asarray(route,dtype=int)
    n = len(cells)
    idx = np.arange(n)
    # Use a short chord to avoid flipping the normal on staircase steps.
    tangent = cells[np.minimum(idx+3,n-1)] - cells[np.maximum(idx-3,0)]
    axis = np.argmax(np.abs(tangent),axis=1)
    sign = np.sign(tangent[idx,axis])
    normal = np.column_stack((-axis,1-axis))*sign[:,None]
    # Measure the nearest hazardous column on both sides. The projection
    # of one grid step onto the true normal cancels in the midpoint.
    limit = min(32,int(1./res))
    steps = np.arange(1,limit+1)
    h,w = grid.shape
    def sides(direction):
        x,y = (cells[:,None,:]+direction*normal[:,None,:]*steps[None,:,None]).transpose(2,0,1)
        inside = (x>=0)&(x<w)&(y>=0)&(y<h)
        return np.min(np.where(inside & hazards[y.clip(0,h-1),x.clip(0,w-1)],steps,np.inf),axis=1)
    distance = _midline_shift(sides(1),sides(-1))
    distance[[0,-1]]=0.
    if not np.any(abs(distance)>.5):
        return route
    # Up to two cells towards the midpoint. Moving farther requires
    # subsequent planning cycles. Every intermediate cell must be free.
    k = min(2,int(.20/res))
    offsets = np.arange(k+1)[None,:]*np.sign(distance[:,None]).astype(int)
    choices = cells[:,None,:]+offsets[:,:,None]*normal[:,None,:]
    x,y = choices.transpose(2,0,1)
    valid = (x>=0)&(x<w)&(y>=0)&(y<h)
    x,y = x.clip(0,w-1),y.clip(0,h-1)
    valid &= grid[y,x]==0
    valid = np.logical_and.accumulate(valid,axis=1)
    valid &= abs(offsets)<=np.ceil(abs(distance[:,None]))
    # Dynamic programming over the narrow set of alternatives. Preserve
    # eight-connectivity, direction of progress and both diagonal side cells.
    delta = choices[1:,None,:,:]-choices[:-1,:,None,:]
    allowed = (np.max(abs(delta),axis=3)==1)
    allowed &= np.sum(delta*np.diff(cells,axis=0)[:,None,None,:],axis=3)>=0
    allowed &= grid[y[:-1,:,None],x[1:,None,:]]==0
    allowed &= grid[y[1:,None,:],x[:-1,:,None]]==0
    edge = np.sqrt(np.sum(delta**2,axis=3))
    change = delta-np.diff(cells,axis=0)[:,None,None,:]
    edge += .12*np.sum(change**2,axis=3)
    error = .45*np.abs(distance[:,None]-offsets)+.04*abs(offsets)
    cost = np.where(allowed & valid[1:,None,:],edge+error[1:,None,:],np.inf)
    best = np.full(k+1,np.inf)
    best[0]=0.
    parents = []
    for step in cost:
        totals = best[:,None]+step
        parents.append(totals.argmin(axis=0))
        best = totals.min(axis=0)
    if not np.isfinite(best[0]):
        return route
    index = np.zeros(n,int)
    for i in range(n-2,-1,-1):
        index[i]=parents[i][index[i+1]]
    result = choices[idx,index]
    if np.array_equal(result,cells):
        return route
    length = np.linalg.norm(np.diff(result,axis=0),axis=1).sum()
    if length>1.08*np.linalg.norm(np.diff(cells,axis=0),axis=1).sum():
        return route
    adjusted = list(map(tuple,result.tolist()))
    return adjusted if len(set(adjusted))==n else route


def _goal_score(progress, lateral, penalty):
    # Bound the preference to 20 cm of forward progress even for tuned weights.
    return progress - lateral - .20*np.minimum(penalty, 1.)


def astar(blocked, start, goal, budget_s, *, departure=None, penalty=None):
    h, w = blocked.shape
    def free(c, leaving=False):
        x, y = c
        return (0 <= x < w and 0 <= y < h and
                (not blocked[y,x] or (leaving and departure[y,x])))
    if not free(start, departure is not None):
        return [], 'start_in_collision_or_outside_test_area'
    if not free(goal):
        return [], 'goal_in_collision_or_outside_test_area'
    deadline = time.monotonic()+budget_s
    # A one-cell closed border makes all neighbour and diagonal side
    # lookups safe. Keep the old (x,y) heap tie-break and strict destination.
    stride = w+2
    strict = np.pad(blocked == 0, 1).ravel().tolist()
    exits = np.pad(departure, 1).ravel().tolist() if departure is not None else None
    allowed = [a or b for a,b in zip(strict,exits)] if exits is not None else strict
    costs = np.pad(penalty, 1).ravel().tolist() if penalty is not None else None
    gx, gy = map(int, goal)
    sx, sy = map(int, start)
    first = (sy+1)*stride+sx+1
    last = (gy+1)*stride+gx+1
    diagonal = math.sqrt(2.)
    moves = [(dx,dy,dx+dy*stride,diagonal if dx and dy else 1.)
             for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1))]
    scores = [math.inf]*len(strict)
    parent = [-1]*len(strict)
    scores[first] = 0.
    q = [(0., 0., sx, sy, first)]
    while q:
        if time.monotonic() > deadline:
            return [], 'planning_timeout'
        _, cost, x, y, node = heapq.heappop(q)
        if cost != scores[node]:
            continue
        if node == last:
            route = []
            while node >= 0:
                row, col = divmod(node,stride)
                route.append((col-1,row-1))
                node = parent[node]
            return route[::-1], 'obstacle_only_path_preview'
        # After leaving the departure region, no step may re-enter it.
        usable = allowed if exits is not None and exits[node] else strict
        for dx, dy, offset, step in moves:
            child = node+offset
            if not usable[child]:
                continue
            if dx and dy and not (usable[node+dx] and usable[node+dy*stride]):
                continue
            if costs is not None:
                step *= 1. + .5*(costs[node]+costs[child])
            score = cost+step
            if score < scores[child]:
                scores[child], parent[child] = score, node
                cx, cy = x+dx, y+dy
                ax, ay = abs(cx-gx), abs(cy-gy)
                estimate = max(ax,ay)+(diagonal-1.)*min(ax,ay)
                heapq.heappush(q, (score+estimate,score,cx,cy,child))
    return [], 'no_collision_free_route'


def reachable_direction_goal(grid, start, origin, resolution, position, axis, horizon, budget_s,
                             *, ground=None, departure=None, penalty=None, components=None):
    """Pick an observed forward cell in the start's four-connected free region."""
    h,w=grid.shape;x,y=start
    free = grid==0
    reachable = free if departure is None else free | departure
    if not (0<=x<w and 0<=y<h and reachable[y,x]):
        return [],None,'start_in_collision_or_outside_test_area'
    started=time.monotonic()
    if components is None:
        components,_=label(reachable)
    yy,xx=np.nonzero(free & (components==components[y,x]))
    dx=origin[0]+(xx+.5)*resolution-position[0]
    dy=origin[1]+(yy+.5)*resolution-position[1]
    progress=dx*axis[0]+dy*axis[1]
    lateral=np.abs(dx*axis[1]-dy*axis[0])
    mask=(progress>=.3)&(progress<=horizon)&(np.hypot(dx,dy)<=horizon)&(lateral<=np.maximum(.5,progress*.5))
    if ground is not None:
        mask &= ground[yy,xx]
    if not np.any(mask):return [],None,'no_reachable_forward_goal'
    indices=np.flatnonzero(mask)
    extra = 0. if penalty is None else penalty[yy[mask],xx[mask]]
    i=indices[np.argmax(_goal_score(progress[mask], lateral[mask], extra))]
    goal=(int(xx[i]),int(yy[i]))
    remaining=budget_s-(time.monotonic()-started)
    if remaining<=0:return [],None,'planning_timeout'
    route,reason=astar(grid!=0,start,goal,remaining,departure=departure,penalty=penalty)
    return route,goal if route else None,reason


def route_diagnostics(grid, start, goal, origin, resolution, *, departure=None, brief=False):
    """Explain a failed search; relaxed searches are diagnostic only, never commands."""
    h,w=grid.shape
    def inside(c):return 0<=c[0]<w and 0<=c[1]<h
    names={-1:'unknown',0:'assumed_usable',50:'clearance',100:'obstacle'}
    def kind(c):return names.get(int(grid[c[1],c[0]]),'invalid') if inside(c) else 'outside'
    if brief:
        return dict(start_type=kind(start),goal_type=kind(goal),detail='live_summary')
    def accessible(c):
        x,y=c
        return inside(c) and (grid[y,x]==0 or (departure is not None and departure[y,x]))
    reachable=set();todo=deque([start] if accessible(start) else [])
    frontier={};nearest=None
    while todo:
        c=todo.popleft()
        if c in reachable:continue
        reachable.add(c)
        if nearest is None or math.dist(c,goal)<math.dist(nearest,goal):nearest=c
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)):
            n=(c[0]+dx,c[1]+dy)
            if accessible(n):
                if n not in reachable:todo.append(n)
            else:frontier[n]=kind(n)
    counts={name:sum(v==name for v in frontier.values()) for name in ('unknown','clearance','obstacle','outside')}
    samples=sorted(frontier,key=lambda c:math.dist(c,goal))[:8]
    result=dict(start_type=kind(start),goal_type=kind(goal),reachable_cells=len(reachable),frontier_counts=counts,
        nearest_reachable_to_goal_m=math.dist(nearest,goal)*resolution if nearest is not None else None,
        blocking_samples=[dict(world_xy=(origin+(np.asarray(c)+.5)*resolution).tolist(),kind=frontier[c]) for c in samples])
    if inside(start) and inside(goal):
        for name,mask in [('allow_unknown', (grid!=0)&(grid!=-1)),('allow_clearance',(grid!=0)&(grid!=50)),('obstacles_only',grid==100)]:
            path,reason=astar(mask,start,goal,.08,departure=departure)
            result[name]=dict(route_exists=bool(path),reason=reason)
    return result


def route_hazard_kernel(settings, dx, dy, voxel_size):
    """Necessary clearance for a route centre, not permission to move.

    The inscribed disk fits inside the body at every heading. Compute distance
    to the cell plus voxel square instead of padding every axis by its diagonal.
    """
    half = (settings['grid_resolution_m'] + voxel_size) / 2
    radius = min(settings['robot_width_m'], settings['robot_length_m']) / 2
    return np.hypot(np.maximum(abs(dx)-half, 0.), np.maximum(abs(dy)-half, 0.)) <= (
        radius + settings['collision_margin_m'])


def start_zone_contains(dx, dy, resolution, radius):
    """The entire cell, including its farthest corner, must be confirmed."""
    half = resolution / 2
    return np.hypot(np.abs(dx)+half, np.abs(dy)+half) <= radius


def settings_check(s):
    for key,default,limit in (('edt_soft_range_m',.30,2.),('edt_center_radius_m',.20,.50)):
        value = s.setdefault(key,default)
        if type(value) not in (float,int) or not 0 < value <= limit:
            raise ValueError('invalid_setting:'+key)
    for key,default in (('edt_clearance_weight',.045),('edt_center_weight',.055),('route_direction_weight',.06)):
        value = s.setdefault(key,default)
        if type(value) not in (float,int) or not 0 <= value <= 2.:
            raise ValueError('invalid_setting:'+key)
    for name in ('ground_refine_motion_priority','history_ground_review','rolling_direction_goal'):
        if type(s.setdefault(name, False)) is not bool:
            raise ValueError('invalid_setting:'+name)
    if type(s.setdefault('auto_floor', False)) is not bool:
        raise ValueError('invalid_setting:auto_floor')
    if type(s.get('start_assumed_safe',False)) is not bool:
        raise ValueError('invalid_setting:start_assumed_safe')
    zone_radius = s.setdefault('start_zone_radius_m', 0.)
    if type(zone_radius) not in (float, int) or not 0 <= zone_radius <= .8:
        raise ValueError('invalid_setting:start_zone_radius_m')
    if s.setdefault('ground_model','local') not in ('local','fixed'):
        raise ValueError('invalid_setting:ground_model')
    if type(s.setdefault('ground_multiscale', False)) is not bool:
        raise ValueError('invalid_setting:ground_multiscale')
    delta = s.setdefault('ground_huber_delta_m', .05)
    if type(delta) not in (int,float) or not 0 < delta <= .05:
        raise ValueError('invalid_setting:ground_huber_delta_m')
    for key,default,maximum in (('ground_centre_residual_m',delta,.08),
                                ('deskewed_timeout_s',.25,.30)):
        value = s.setdefault(key,default)
        if type(value) not in (float,int) or not 0 < value <= maximum:
            raise ValueError('invalid_setting:'+key)
    limit = s.setdefault('ground_refine_max_cells', 256)
    if type(limit) is not int or not 1 <= limit <= 2048:
        raise ValueError('invalid_setting:ground_refine_max_cells')
    angle = s.setdefault('ground_fit_max_slope_deg',30.)
    if type(angle) not in (int,float) or not 0 < angle <= 45:
        raise ValueError('invalid_setting:ground_fit_max_slope_deg')
    for k in ('grid_resolution_m', 'preview_radius_m', 'robot_radius_m', 'collision_margin_m',
              'robot_envelope_height_m', 'ground_tolerance_m', 'floor_exclusion_m', 'voxel_size_m', 'input_timeout_s',
              'pose_timeout_s', 'max_pair_skew_s', 'planning_budget_s', 'goal_distance_m',
              'candidate_max_speed_mps', 'candidate_max_yaw_rps', 'direction_timeout_s'):
        if type(s.get(k)) not in (float, int) or not math.isfinite(s[k]) or s[k] <= 0:
            raise ValueError('invalid_setting:'+k)
    if not .05 <= s['grid_resolution_m'] <= .25 or not 1 <= s['preview_radius_m'] <= 8:
        raise ValueError('unsupported_preview_grid')
    if (not s['ground_tolerance_m'] <= s['floor_exclusion_m'] < s['robot_envelope_height_m']
            or s['robot_radius_m'] >= s['preview_radius_m']):
        raise ValueError('invalid_preview_geometry')
    if s.get('footprint_shape')=='rectangle':
        horizon = s.get('sweep_horizon_s')
        if type(horizon) not in (int,float) or not 0 < horizon <= 5:
            raise ValueError('invalid_setting:sweep_horizon_s')
        for k in ('robot_length_m','robot_width_m'):
            if type(s.get(k)) not in (int,float) or not math.isfinite(s[k]) or not 0<s[k]<2:
                raise ValueError('invalid_rectangle_geometry:'+k)
    # Keep the direction target inside the usable window, away from boundary inflation.
    boundary_margin=s['collision_margin_m']+(s['voxel_size_m']+s['grid_resolution_m'])*math.sqrt(.5)
    body_reach=(math.hypot(s['robot_length_m']/2,s['robot_width_m']/2)
                if s.get('footprint_shape')=='rectangle' else s['robot_radius_m'])
    if s['goal_distance_m']+body_reach+boundary_margin+s['grid_resolution_m'] >= s['preview_radius_m']:
        raise ValueError('direction_horizon_exceeds_usable_window')
    if s['fixed_frame'] != 'odom' or s['body_frame'] != 'base_link':
        raise ValueError('native_frame_contract_required')
    if s.get('floor_z_m') is not None and not math.isfinite(s['floor_z_m']):
        raise ValueError('invalid_fixed_floor')
    return s


def _review_complete(count, elapsed, receipt_elapsed):
    return count >= 5 and min(elapsed, receipt_elapsed) >= .5


def _review_continues(previous, sample, timeout):
    gap = min(.35, timeout)
    return (0 < sample[0]-previous[0] <= gap and 0 < sample[1]-previous[1] <= gap
            and sample[2]==previous[2] and sample[3]!=previous[3])


def _clean_support(centre, neighbours):
    # All four quadrants in the former hazard cell, plus measured support
    # in each side neighbour. A single conflicting return sets bit 4.
    return _support_problem(centre,neighbours) is None


def _support_problem(centre, neighbours):
    if centre >= 16:
        return 'column_conflict'
    if centre != 15:
        return 'incomplete_quadrants'
    if any(value >= 16 for value in neighbours):
        return 'neighbour_conflict'
    if len(neighbours)!=4 or any(value <= 0 for value in neighbours):
        return 'neighbour_missing'
    return None


def _reclassified(required, observed, size):
    """An unchanged floor below a disappeared elevated return is insufficient."""
    return bool(required and required[0] == size and required[1]
                and required[1].issubset(observed))


def _column_returns(points, cells, resolution):
    """Index exact occupied XYZ returns only for the sparse columns of interest."""
    if not cells:
        return {}
    keys = np.asarray(list(cells), dtype=int)
    lo, hi = keys.min(axis=0), keys.max(axis=0)
    mask = np.zeros(tuple(hi-lo+1), dtype=bool)
    mask[tuple((keys-lo).T)] = True
    xy = np.floor(points[:,:2]/resolution).astype(int)
    x,y = (xy-lo).T
    valid = np.flatnonzero((x>=0)&(y>=0)&(x<mask.shape[0])&(y<mask.shape[1]))
    found = {}
    for i in valid[mask[x[valid],y[valid]]]:
        found.setdefault(tuple(xy[i]),set()).add(tuple(points[i]))
    return found


def _cross_problem(coverage, x, y):
    if not (0 < x < coverage.shape[1]-1 and 0 < y < coverage.shape[0]-1):
        return 'coverage_edge'
    return _support_problem(coverage[y,x], (coverage[y-1,x], coverage[y+1,x],
                                          coverage[y,x-1], coverage[y,x+1]))



@dataclass
class _CloudUpdate:
    """One isolated observation. No references to mutable map or review state."""
    s: dict
    clock: StreamLease
    mono: float
    generation: int
    centre: np.ndarray
    target: object
    anchor: object
    pose: object
    pose_valid: bool
    floor_z: float
    current_voxel_size: float
    voxel_size: float
    verified: bool
    measured_size: object
    previous_planes: object = None

    def fit(self, a):
        self.fit_started = time.monotonic()
        self.fit_trace = {'previous_planes': self.previous_planes}
        self.next_anchor = None
        # Use the current resolution for Z classification. Retain the
        # larger historical size only for conservative XY inflation.
        half = self.current_voxel_size*.5
        self.ground_band = self.s['ground_tolerance_m']
        centre = self.centre
        distance = np.linalg.norm(a[:,:2]-centre, axis=1)
        in_area = distance <= self.s['preview_radius_m']
        reach = self.s['preview_radius_m']+self.s['robot_radius_m']+self.voxel_size
        near_area = distance <= reach
        mask_radius = self.s.get('preview_assumed_self_radius_m', 0.)
        if not math.isfinite(mask_radius) or not 0 <= mask_radius <= .6:
            raise ValueError('invalid_preview_self_mask')
        if self.pose is not None and mask_radius:
            outside_self = np.linalg.norm(a[:,:2]-self.pose['position'][:2],axis=1) > mask_radius
            in_area &= outside_self
            near_area &= outside_self

        if self.s['ground_model']=='local':
            started = time.monotonic()
            focus = None
            if (self.s['ground_refine_motion_priority'] and self.s.get('footprint_shape')=='rectangle'
                    and self.pose is not None and self.pose_valid
                    and abs(self.pose['stamp']-self.clock.last) <= self.s['max_pair_skew_s']):
                yaw = Rotation.from_quat(self.pose['quaternion']).as_euler('xyz')[2]
                focus = (self.pose['position'][:2],yaw,self.voxel_size)
            dz = np.full(len(a),np.nan)
            supported = np.zeros(len(a),bool)
            local_dz, support, self.next_anchor, self.ground_fit = estimate_ground(
                a[near_area], centre, self.anchor, self.s, self.current_voxel_size,
                focus=focus, trace=self.fit_trace)
            dz[near_area], supported[near_area] = local_dz, support
            self.ground_fit['compute_ms'] = (time.monotonic()-started)*1000
            self.ground_fit['unreferenced_voxels'] = int(np.isnan(dz[in_area]).sum())
        else:
            dz = a[:,2] - self.floor_z
            supported = np.ones(len(a),bool)
            self.ground_fit = dict(model='fixed',state='fixed')
        above = dz-half > self.s['robot_envelope_height_m']
        collision = (dz+half >= self.s['floor_exclusion_m']) & ~above
        ground = supported & (np.abs(dz) <= self.ground_band) & ~collision
        low = (dz > self.ground_band) & ~collision & ~above
        self.out_of_envelope_points = int(above.sum())

        def cells(mask):
            x, y = np.floor(a[mask,:2]/self.s['grid_resolution_m']).astype(int).T
            return set(zip(x.tolist(), y.tolist()))

        self.ground = cells(ground & in_area)
        self.ground_index = np.asarray(list(self.ground),int).reshape(-1,2)
        self.low_returns = cells(low & near_area)
        self.obstacles = cells(collision & near_area)
        self.reach = reach
        self.ground_points = int((ground & in_area).sum())
        self.display_returns = (a, ground, collision, low, in_area, half)
        self.fit_finished = time.monotonic()
        return self


@dataclass(frozen=True)
class Reference:
    """Geometry only. No speed, clearance decision or reusable motion permit."""
    key: tuple
    started: float
    stamp: float
    origin: np.ndarray
    cells: tuple
    selection: str

    def matches(self, key, now):
        return self.key == key and 0 <= now-self.started < .30

    def validated_suffix(self, start, origin, res, grid, ground, *, report=None):
        """Only return a fully usable suffix. A clear prefix is diagnostic
        evidence for waiting, never a route that may grant a new lease."""
        def reject(reason, cell=None, prefix=None):
            if report is not None:
                report['reason'] = reason
                if cell is not None:
                    x,y = map(int,cell)
                    report.update(cell=[x,y],cell_xy=(origin+(np.array([x,y])+.5)*res).tolist(),
                                  grid_value=int(grid[y,x]))
                if prefix is not None and len(prefix)>1:
                    report['prefix_end_xy'] = (origin+(prefix[-1]+.5)*res).tolist()
            return None

        # World cells survive a rolling origin. Trim only the first few
        # already traversed cells; never jump to a later hairpin.
        offset = np.rint((self.origin-origin)/res).astype(int)
        first = (start[0]-offset[0],start[1]-offset[1])
        try:
            index = self.cells.index(first,0,4)
        except ValueError:
            # A lateral step during the worker's search may miss the first
            # cell. Only reconnect to the very next neighbour. Validate the
            # replacement edge and both diagonal side cells below.
            if (len(self.cells)<3 or
                    max(abs(a-b) for a,b in zip(first,self.cells[1])) != 1):
                return reject('start_off_route')
            cells = np.asarray((first,)+self.cells[1:],int)+offset
        else:
            if len(self.cells)-index < 2:
                return reject('at_route_end')
            cells = np.asarray(self.cells[index:],int)+offset
        x,y = cells.T
        if x.min()<0 or y.min()<0 or x.max()>=grid.shape[1] or y.max()>=grid.shape[0]:
            return reject('route_outside_grid')
        # A blocked corner belongs to the edge entering the following cell.
        bad = grid[y,x]!=0
        side_x = grid[y[:-1],x[1:]]!=0
        side_y = grid[y[1:],x[:-1]]!=0
        bad[1:] |= side_x | side_y
        if bad.any():
            i = int(bad.argmax())
            if i and side_x[i-1]:
                return reject('diagonal_blocked',(x[i],y[i-1]),cells[:i])
            if i and side_y[i-1]:
                return reject('diagonal_blocked',(x[i-1],y[i]),cells[:i])
            return reject('cell_blocked',cells[i],cells[:i])
        if not ground[y[-1],x[-1]]:
            return reject('goal_no_ground',cells[-1],cells[:-1])
        return cells


def arc_block(grid, origin, res, position, yaw, speed, rate, horizon):
    """Extra waiting-only check on the current inflated route grid.
    Bound every centre between consecutive samples by half a step of travel.
    The independent full rectangle sweep still checks factory voxels.
    """
    steps = max(1,math.ceil(abs(speed)*horizon/(.5*res)))
    pad = abs(speed)*horizon/(2*steps)
    for i in range(steps+1):
        centre,_ = integrate_twist(position,yaw,speed,rate,horizon*i/steps)
        x0,y0 = np.floor((centre-origin-pad)/res).astype(int)
        x1,y1 = np.floor((centre-origin+pad)/res).astype(int)
        for y in range(y0,y1+1):
            for x in range(x0,x1+1):
                if not (0<=y<grid.shape[0] and 0<=x<grid.shape[1]) or grid[y,x]!=0:
                    return [int(x),int(y)]
    return None


class RoutePlanner:
    """One background refresh, consumed only on the tracking thread."""
    def __init__(self, executor):
        self.executor = executor
        self.pending = self.reference = self.refresh = self.diagnostics = None
        self.epoch = 0
        self.notify = None
        self.tracking = False
        self.dispatched = self.failure = None
        self.pending_key = None

    def finished(self):
        return self.pending is not None and self.pending.done()

    def request(self, job):
        # One running search, at most one queued replacement. Only the
        # safety loop consumes the result. Workers never access the engine.
        if self.pending is not None:
            if self.pending_key == job['key']:
                return
            self.pending.cancel()
        self.pending_key = job['key']
        self.pending = self.executor.submit(_search_reference, **job)
        if self.notify is not None:
            self.pending.add_done_callback(self.notify)

    def local_guide(self, key, now):
        # Only the pursuit point survives. Never reuse a collision verdict
        # or steer on the basis of a previous A+B, map reset or key press.
        if not self.tracking or self.dispatched is None:
            return None
        ref, started, _, pursuit = self.dispatched
        if not 0 <= now-started < MAX_AGE or 'target_xy' not in pursuit:
            return None
        same = ref.key == key
        if not same:
            # A rolling target can advance without a new key press.
            _, old_command = ref.key[2]
            if (old_command is None or old_command != key[2][1]
                    or ref.key[:2] != key[:2] or ref.key[3:] != key[3:]):
                return None
        return np.asarray(pursuit['target_xy'],float), started+MAX_AGE

    def sent(self, snap):
        if snap.get('reason') == 'local_arc_checked':
            # Never feed a local-only decision back into its own horizon.
            return
        if self.reference is None or not snap.get('route_reused'):
            self.dispatched = None
            return
        self.dispatched = (self.reference, snap['tracking_started'],
                           tuple(snap['candidate']), snap['pursuit'])

    def transition(self, key, now, start, origin, res, grid, ground,
                   position, yaw, settings, report):
        """Check the last dispatched motion while its replacement is pending.
        Never re-arm, extend the lease, or take a twist from a pending job.
        """
        if not self.tracking or self.dispatched is None:
            report['wait'] = 'not_tracking'
            return None
        ref, _, twist, pursuit = self.dispatched
        same = ref.key[2] == key[2]
        report.update(same_command=same,prior_age_ms=round(1000*(now-ref.started),2))
        if not ref.matches(key[:2]+(ref.key[2],)+key[3:],now):
            report['wait'] = 'reference_expired_or_reset'
            return None
        check = report['prior'] = {}
        full = ref.validated_suffix(start,origin,res,grid,ground,report=check)
        # A change elsewhere on this route invalidates the next plan, not
        # necessarily the motion already in progress. Test that exact arc
        # below; do not use pursuit lookahead as a stopping distance.
        if full is None and (not same or check['reason'] not in
                ('diagonal_blocked','cell_blocked','goal_no_ground')):
            report['wait'] = 'route_mismatch'
            return None
        report['arc_travel_m'] = abs(twist[0])*settings['sweep_horizon_s']
        hit = arc_block(grid,origin,res,position,yaw,*twist,settings['sweep_horizon_s'])
        if hit is not None:
            report.update(wait='arc_blocked',arc_cell=hit)
            return None
        report['wait'] = 'full_route' if full is not None else 'current_arc'
        return (*twist,pursuit['bearing_rad'])

    def invalidate(self):
        self.epoch += 1
        self.dispatched = self.failure = None
        self.reference = self.refresh = self.diagnostics = None
        if self.pending is not None:
            self.pending.cancel()
            self.pending = None

    def submit_refresh(self):
        if self.refresh is not None and self.pending is None:
            self.request(self.refresh)
        self.refresh = None

    def poll(self, key, now):
        self.failure = None
        if self.finished():
            result, self.pending = self.pending.result(), None
            ref = result['reference']
            if ref.matches(key,now) and (self.reference is None or ref.started > self.reference.started):
                self.remember(result)
                if not ref.cells:
                    self.failure = result
        if self.reference is not None and not self.reference.matches(key,now):
            self.reference = self.diagnostics = None
        return self.reference

    def remember(self, result):
        ref = result['reference']
        self.reference = ref if ref.cells else None
        # Retain the original search costs only for same-map diagnostics.
        self.diagnostics = result if ref.cells else None


def _search_reference(*, key, mono, stamp, settings, origin, xy, pos, target, grid,
                      blocked, ground, hazards, start, goal, departure, evidence,
                      directional, latch, axis, norm):
    """Read a single map snapshot. This function never reads the live engine."""
    res = settings['grid_resolution_m']
    out = dict(goal=target.tolist(),requested_goal_evidence=evidence)
    # One field per goal check. Never modify the hard mask, departure
    # permission, ground support requirement or sweep evidence.
    edt_start = time.monotonic()
    edt, penalty = route_cost_field(blocked, grid, settings)
    heading = target-pos[:2]
    heading_length = np.linalg.norm(heading)
    if heading_length > res:
        ux,uy = heading/heading_length
        lateral = (xy[:,:,0]-pos[0])*uy - (xy[:,:,1]-pos[1])*ux
        penalty = penalty + _direction_cost(lateral,settings['route_direction_weight'])
    out['edt'] = dict(compute_ms=round((time.monotonic()-edt_start)*1000, 3))
    search_start = time.monotonic()
    components = None
    # A valid diagonal always has a four-connected alternative. Reject
    # disconnected targets before spending the budget exhausting A*.
    # The one-way departure exception still goes through the full search.
    if (directional and departure is None
            and out['requested_goal_evidence']=='ground_candidate'
            and grid[start[1],start[0]] == 0):
        components,_ = label(grid==0)
    # A declared start is a departure exception, never a destination.
    if out['requested_goal_evidence']=='assumed_start':
        route, reason = [], 'goal_ground_unobserved'
    elif components is not None and components[start[1],start[0]] != components[goal[1],goal[0]]:
        route, reason = [], 'no_collision_free_route'
    else:
        route, reason = astar((grid!=0), start, goal, settings['planning_budget_s'],
                              departure=departure, penalty=penalty)
    if directional:
        out['desired_goal'] = target.tolist()
        out['goal_selection'] = 'desired'
        if not route and reason != 'planning_timeout':
            route, local_goal, reason = reachable_direction_goal(
                grid,start,origin,res,pos[:2],axis/norm,
                min(norm,settings['goal_distance_m']) if latch else settings['goal_distance_m'],
                settings['planning_budget_s'],
                ground=ground, departure=departure, penalty=penalty,components=components)
            if local_goal is not None:
                goal=local_goal
                out['goal']=(origin+(np.asarray(goal)+.5)*res).tolist()
                out['goal_selection']='reachable_local'
            else:
                out['goal']=None
                out['goal_selection']='none'
    out['search_ms'] = round(1000*(time.monotonic()-search_start), 2)
    before_center = time.monotonic()
    original = route
    if route and departure is None and settings.get('footprint_shape')=='rectangle':
        route = center_route(original,grid,hazards,res)
    out['route_metrics'] = route_metrics(route,penalty,res)
    out['centering'] = dict(changed=route is not original,
        raw_metrics=route_metrics(original,penalty,res) if route is not original else out['route_metrics'],
        compute_ms=round(1000*(time.monotonic()-before_center),3))
    # Consumer is isolated from planning. All arrays belong to this snapshot.
    if route:
        rx, ry = np.asarray(route, dtype=int).T
        out['edt'].update(min_distance_m=float(edt[ry,rx].min()),
                          goal_distance_m=float(edt[ry[-1],rx[-1]]),
                          mean_penalty=float(penalty[ry,rx].mean()))
        if route is not original:
            out['centering']['raw_xy'] = (origin+(np.asarray(original)+.5)*res).tolist()
    return dict(reference=Reference(key,mono,stamp,origin,tuple(route),
                                    out.get('goal_selection','desired')),
                reason=reason,goal=goal,fields=out,penalty=penalty)


class ObstaclePreview:
    def __init__(self, settings, *, latch_direction_goal=False, remote_start=False):
        self.s = settings_check(dict(settings))
        # The older voxel-only preview has no motion link. Do not run its
        # historical review or its coverage calculations on the fused path.
        if self.s.get('topics',{}).get('deskewed'):
            self.s['history_ground_review'] = False
        self.latch_direction_goal = latch_direction_goal
        self.direction_target = None
        self.direction_command = None
        self.direction_axis = None
        self.voxel_clock = StreamLease(timeout=self.s['input_timeout_s'])
        self.scan = (Deskewed(self.s,StreamLease(self.s['deskewed_timeout_s']))
                     if self.s.get('topics',{}).get('deskewed') else None)
        self.pose_clock = StreamLease(timeout=self.s['pose_timeout_s'])
        self.pose = None
        self.floor_z = self.s.get('floor_z_m')
        self.floor_source = 'preset' if self.floor_z is not None else 'manual_required'
        if self.floor_z is None and self.s['ground_model']=='local' and self.s['auto_floor']:
            self.floor_source = 'searching'
        self.floor_samples = deque(maxlen=3)
        self.ground_anchor = None
        self.area_centre = None
        self.start_zone_radius = self.s['start_zone_radius_m'] if self.s.get('start_assumed_safe') else 0.
        self.start_zone_centre = None
        self.remote_start = remote_start
        self.zone_press = None
        self.zone_error = None
        self.pose_history = deque(maxlen=64)
        self.goal = None
        self.direction = None
        self.source_stamp = 0.
        self.floor_pose = None
        self.last_error = None
        self.restart_required = False
        self.compute_samples = deque(maxlen=200)
        self.fit_samples = deque(maxlen=100)
        self.generation = 0
        self.reset_mono = -math.inf
        self.roll_count = 0
        self.last_roll_stamp = None
        self.history_cleared = 0
        self._reset_evidence()

    def _reset_evidence(self, mono=None, *, keep_hazards=False):
        if keep_hazards:
            self._retire_voxels(set())
        self.generation += 1
        self.roll_since = None
        self.fit_trace = {}
        self._break_review()
        self.voxel_obstacles = set()
        if self.scan:
            self.scan.reset()
        self.recheck = None
        if mono is not None:
            self.reset_mono = max(self.reset_mono, mono)
        self._projection = None
        self.display_returns = None
        self.ground = set()
        self.ground_index = None
        self.next_anchor = None
        self.ground_fit = dict(model=self.s['ground_model'],state='waiting_for_voxels')
        self.obstacles = set()
        self.low_returns = set()
        # Bounded by the declared area. Timestamps refer to snapshots, not
        # physical measurements. Only an actual hazard updates its entry.
        if not keep_hazards:
            self.hazard_stamps = {}
            self.reviewable = set()
            self.mixed_columns = {}
            self.voxel_size = self.s['voxel_size_m']
            self.current_voxel_size = self.voxel_size
            self.voxel_size_verified = False
        self.received_points = self.ground_points = self.out_of_envelope_points = 0
        self.voxel_clock.invalidate()

    def _break_review(self):
        if self.scan:
            self.scan.break_sequence()
        self.review_progress = {}
        self.review_block = {}
        self.review_interruption = 'missing_review_evidence'
        self.review_sample = self.previous_review = None

    def _retire_voxels(self, current):
        if self.scan:
            return
        # Only legacy voxel-only previews retain missing voxel occupancy.
        for c in (self.voxel_obstacles | self.low_returns) - current:
            self.hazard_stamps[c] = self.source_stamp
        for c in current & self.hazard_stamps.keys():
            del self.hazard_stamps[c]
            self.review_progress.pop(c,None)

    def _prepare_review(self, points, stamp, mono, hazards, size):
        coverage = self.fit_trace.get('coverage')
        self.reviewable.difference_update(hazards)
        if (size is None or not self.voxel_size_verified or
                self.current_voxel_size > self.s['grid_resolution_m']*.5+1e-6):
            self._break_review()
            return
        ox,oy = self.fit_trace.get('origin',(0,0))
        # Keep the existing clean-cross policy for newly exposed ground.
        # Mixed columns also enter review, but need positive evidence at
        # every formerly hazardous XYZ, not just the floor underneath.
        mixed = {cell for cell in hazards if coverage is None or cell in self.mixed_columns
                 or (int(coverage[cell[1]-oy,cell[0]-ox]) & 15) == 15}
        if mixed:
            _, _, collision, low, _, _ = self.display_returns
            returns = _column_returns(points[collision | low], mixed, self.s['grid_resolution_m'])
            for cell in mixed:
                old_size, old = self.mixed_columns.get(cell,(size,set()))
                required = old | returns.get(cell,set())
                # Bound retained evidence. Overflow or a resolution change
                # requires a new map, never silently discard a hazard.
                self.mixed_columns[cell] = ((size,required) if old_size==size
                                            and 0 < len(required)<=64 else (None,set()))
        self.reviewable.update(hazards)
        if coverage is None:
            self._break_review()
            return
        if self.review_sample is not None:
            self._break_review()  # an intervening cloud was never validated
        if self.reviewable and self.hazard_stamps:
            self.review_sample = (stamp, mono, self.current_voxel_size,
                                  zlib.crc32(np.ascontiguousarray(points)))
        else:
            self._break_review()

    def _review_history(self):
        # Called only after snapshot() verifies the pose and cloud leases.
        # Several planner checks can share a single source observation.
        if self.review_sample is None:
            return
        stamp, mono, _, _ = self.review_sample
        previous = self.previous_review
        self.previous_review, self.review_sample = self.review_sample, None
        self.review_block = {}
        self.review_interruption = None
        if previous is not None and not _review_continues(previous,self.previous_review,self.s['input_timeout_s']):
            self.review_progress.clear()
            if previous[3] == self.previous_review[3]:
                self.review_interruption = 'repeated_cloud'
                return
        coverage = self.fit_trace['coverage']
        ox,oy = self.fit_trace['origin']
        progress = {}
        cleared = []
        candidates = self.reviewable.intersection(self.ground) - self.obstacles - self.low_returns
        supported = set()
        for cell in candidates:
            x,y = cell[0]-ox,cell[1]-oy
            problem = _cross_problem(coverage,x,y)
            if problem:
                self.review_block[cell] = problem
            elif self.recheck and self.recheck[0]==cell and mono <= self.recheck[1]:
                self.review_block[cell] = 'waiting_for_new_cloud'
            else:
                supported.add(cell)
        # Index the old XYZ positions only for cells passing the cheaper
        # centre and neighbour checks in this very observation.
        mixed = supported.intersection(self.mixed_columns)
        observed = {}
        if mixed:
            points, ground, _, _, inside, _ = self.display_returns
            observed = _column_returns(points[ground & inside], mixed, self.s['grid_resolution_m'])
        for cell in supported:
            if cell in self.mixed_columns and not _reclassified(
                    self.mixed_columns[cell],observed.get(cell,set()),self.current_voxel_size):
                self.review_block[cell] = 'previous_xyz_not_reclassified'
                continue
            count, start, received = self.review_progress.get(cell, (0,stamp,mono))
            progress[cell] = count+1, start, received
            if _review_complete(count+1,stamp-start,mono-received):
                cleared.append(cell)
        self.review_progress = progress
        self._clear_reviewed(cleared)

    def _clear_reviewed(self, cleared):
        for cell in cleared:
            self.review_progress.pop(cell,None)
            self.review_block.pop(cell,None)
            del self.hazard_stamps[cell]
            self.reviewable.remove(cell)
            self.mixed_columns.pop(cell,None)
        self.history_cleared += len(cleared)
        if cleared:
            self._projection = None
        self.ground_fit.update(history_reviewing=len(self.review_progress),history_cleared=len(cleared),
                               history_cleared_total=self.history_cleared)
        if cleared:
            self.ground_fit['cleared_indices'] = [[int(x),int(y)] for x,y in cleared]

    def history_reason(self, cell):
        if cell in self.obstacles:
            return 'obstacle'
        if cell in self.low_returns:
            return 'low_return'
        if cell not in self.reviewable:
            return 'missing_review_evidence'
        if self.review_interruption:
            return self.review_interruption
        if cell not in self.ground:
            return 'ground_missing'
        if cell in self.review_block:
            return self.review_block[cell]
        if cell in self.review_progress:
            return 'collecting_frames'
        return 'waiting_for_new_cloud'

    def restart_review(self, cell, now):
        """Discard only accumulated approvals. Never delete a hazard."""
        if (cell not in self.reviewable or cell in self.obstacles or cell in self.low_returns
                or self.zone_press is not None or self.direction is not None or self.goal is not None
                or not self.voxel_clock.valid(now) or not self.pose_clock.valid(now)):
            return False
        self.recheck = (cell,now)
        self.review_progress.pop(cell,None)
        self.review_block[cell] = 'waiting_for_new_cloud'
        return True

    def remote_start_zone(self, pressed_at):
        """One fixed odom centre per A+B chord. Never use a post-press pose."""
        if not self.remote_start or pressed_at == self.zone_press:
            return
        self.zone_press = pressed_at
        self.zone_error = None
        self.start_zone_centre = None
        if pressed_at is None or not self.start_zone_radius:
            return
        if self.floor_z is None:
            self.zone_error = ('auto_floor_not_ready' if self.floor_source == 'searching'
                               else 'click_floor_to_declare_flat_test_area')
            return
        for received, deadline, xy in reversed(self.pose_history):
            if received <= pressed_at:
                if (pressed_at <= deadline and self.pose is not None
                        and np.linalg.norm(self.pose['position'][:2]-xy) <= self.start_zone_radius):
                    self.start_zone_centre = xy.copy()
                    return
                break
        self.zone_error = 'fresh_odometry_required_for_start_zone'

    def set_floor(self, z, frame, centre=None, *, mono=None, automatic=False):
        if frame != self.s['fixed_frame'] or not math.isfinite(z):
            raise ValueError('floor_frame_or_value_invalid')
        xy = self.pose['position'][:2] if self.pose else centre
        if xy is None or np.asarray(xy).shape != (2,) or not np.isfinite(xy).all():
            raise ValueError('waiting_for_odometry_to_declare_test_area')
        anchor_xy = np.asarray(centre if centre is not None else xy, float)
        if anchor_xy.shape != (2,) or not np.isfinite(anchor_xy).all():
            raise ValueError('invalid_ground_anchor')
        if self.remote_start:
            self.start_zone_centre = None
            self.pose_history.clear()
            if self.zone_press is not None:
                self.zone_error = 'floor_changed_reconfirm_start'
        elif self.start_zone_radius and not automatic:
            if self.pose is None or not self.pose_clock.valid(time.monotonic() if mono is None else mono):
                raise ValueError('fresh_odometry_required_for_start_zone')
            # The operator confirms the area around the robot, not the RViz click.
            self.start_zone_centre = xy.copy()
        self.floor_source = 'auto' if automatic else 'manual'
        self.floor_samples.clear()
        self.floor_z = float(z)
        self.ground_anchor = np.r_[anchor_xy,self.floor_z]
        self.floor_pose = self.pose['position'].copy() if self.pose else None
        self.area_centre = np.asarray(xy, float).copy()
        self.goal = self.direction = None
        self.direction_target = self.direction_command = None
        self._reset_evidence(mono)
        self.last_error = 'waiting_for_voxels_after_area_reset'

    def _confirm_floor(self, candidate):
        """Require three consecutive observations of the same nearby patch."""
        if candidate is None:
            self.floor_samples.clear()
            self.last_error = 'auto_floor_no_support'
            return None
        if any(np.linalg.norm(candidate[:2]-old[:2]) > .15 or
               abs(candidate[2]-old[2]) > .05+1e-6 for old in self.floor_samples):
            self.floor_samples.clear()
        self.floor_samples.append(candidate)
        if len(self.floor_samples) < self.floor_samples.maxlen:
            self.last_error = 'auto_floor_confirming'
            return None
        return np.r_[candidate[:2], np.median([p[2] for p in self.floor_samples])]

    def _initialize_floor(self, points, stamp):
        now = time.monotonic()
        if (self.pose is None or not self.pose_clock.valid(now) or not self.voxel_clock.valid(now)
                or abs(stamp-self.pose['stamp']) > self.s['max_pair_skew_s']):
            self.floor_samples.clear()
            self.last_error = 'auto_floor_waiting_for_fresh_pair'
            return
        previous = self.floor_samples[-1][:2] if self.floor_samples else None
        candidate = nearby_floor(points, self.pose['position'], self.s, self.current_voxel_size, previous)
        anchor = self._confirm_floor(candidate)
        if anchor is not None:
            now = time.monotonic()
            if not self.pose_clock.valid(now) or not self.voxel_clock.valid(now):
                self.floor_samples.clear()
                self.last_error = 'auto_floor_waiting_for_fresh_pair'
                return
            # Use the same reset barrier as manual selection. No authorization
            # or inferred safe circle. Only a subsequent cloud can supply a route.
            self.set_floor(anchor[2], self.s['fixed_frame'], anchor[:2], mono=now, automatic=True)

    def set_goal(self, xy, frame):
        xy = np.asarray(xy, float)
        if frame != self.s['fixed_frame'] or xy.shape != (2,) or not np.isfinite(xy).all():
            raise ValueError('goal_frame_or_value_invalid')
        self.goal, self.direction = xy.copy(), None
        self.direction_target = self.direction_command = None

    def set_direction(self, vector, receipt_mono, *, command=None):
        v = np.asarray(vector, float)
        if v.shape != (3,) or not np.isfinite(v).all() or abs(v[2]) > 1e-6:
            raise ValueError('horizontal_body_direction_required')
        if self.direction_command != command:
            self.direction_target = None
        self.direction_command = command
        if np.linalg.norm(v[:2]) < 1e-6:
            self.direction_target = None
            if self.direction is not None:
                self.goal = self.direction = None
            return
        self.goal = None
        unit = v[:2]/np.linalg.norm(v[:2])
        # A heartbeat can restore input freshness but must not silently
        # re-anchor the same keypad task after the robot has turned.
        if (self.direction is None or (command is None and receipt_mono > self.direction[1])
                or not np.array_equal(unit, self.direction[0])):
            self.direction_target = None
        self.direction = (unit, receipt_mono+self.s['direction_timeout_s'])

    def direction_waypoint(self, position, axis, tracking):
        # Lock the initial world bearing. Advance in steps so that worker
        # requests stay stable between rolls, including while turning.
        distance = self.s['goal_distance_m']
        if self.direction_target is None:
            self.direction_axis = axis.copy()
            self.direction_target = position + distance*self.direction_axis
        elif (tracking and self.s['rolling_direction_goal'] and self.direction_axis is not None
              and np.dot(self.direction_target-position,self.direction_axis) <= distance*.5):
            self.direction_target = position + distance*self.direction_axis
        return self.direction_target

    def navigation_task(self, now, reason):
        """World goal owned by the input command, independent of A+B leases."""
        if self.direction is None:
            return dict(state='IDLE')
        if now > self.direction[1]:
            state = 'INPUT_STALE'
        elif self.direction_target is None:
            state = 'WAITING_FOR_TARGET'
        elif reason == 'direction_goal_reached':
            state = 'REACHED'
        else:
            state = 'ACTIVE'
        return dict(state=state,
                    command_id=self.direction_command[1] if self.direction_command else None,
                    target_xy=list(map(float,self.direction_target)) if self.direction_target is not None else None)

    def _window_motion(self, p, jump, mono):
        moved = self.floor_pose is not None and np.linalg.norm(p-self.floor_pose) > .25
        if not jump and not moved:
            self.roll_since = None
            return
        self.floor_samples.clear()
        follow = self.s.get('reset_map_on_pose_change',False)
        if follow and not jump and self.s['ground_model']=='local':
            # Odometry can arrive immediately AFTER processing a cloud. Keep
            # the measured window and its original deadline until replacement.
            if self.roll_since is None:
                self.roll_since = mono
            return
        if jump and self.s['ground_model']=='local':
            self.ground_anchor = None
        self._reset_evidence(mono, keep_hazards=self.start_zone_centre is not None)
        if not follow:
            self.restart_required=True
            raise ValueError('pose_jump_restart_required')
        self.area_centre=p[:2].copy()
        self.floor_pose=p.copy()

    def _roll_target(self, stamp, mono):
        if (self.roll_since is None or mono < self.roll_since or self.pose is None
                or not self.pose_clock.valid(mono)
                or abs(self.pose['stamp']-stamp) > self.s['max_pair_skew_s']):
            return None
        return self.pose['position']

    def _commit_roll(self, target, anchor, reach, stamp, hazards=None):
        if self.ground_fit['state'] != 'connected':
            # Never retire old evidence on a failed map roll.
            raise ValueError('rolling_ground_'+self.ground_fit['state'])
        if hazards is not None:
            self._retire_voxels(hazards)
        centre = target[:2]
        # World cell keys do not shift. Include the peripheral collision band
        # and half a cell diagonal, so only fully departed cells are evicted.
        res = self.s['grid_resolution_m']
        limit = reach + res*math.sqrt(.5)
        cx, cy = centre
        self.hazard_stamps = {
            cell: stamp for cell, stamp in self.hazard_stamps.items()
            if math.hypot((cell[0]+.5)*res-cx, (cell[1]+.5)*res-cy) <= limit}
        self.obstacles.intersection_update(self.hazard_stamps)
        retained = self.hazard_stamps.keys() | (hazards if hazards is not None else set())
        self.reviewable.intersection_update(retained)
        if self.scan:
            for cell in list(self.scan.hits):
                if math.hypot((cell[0]+.5)*res-cx,(cell[1]+.5)*res-cy)>limit:
                    del self.scan.hits[cell]
                    self.scan.confirmed.discard(cell)
        self.mixed_columns = {k:v for k,v in self.mixed_columns.items() if k in retained}
        self.area_centre = centre.copy()
        self.floor_pose = target.copy()
        self.ground_anchor = anchor
        self.roll_since = None
        self.roll_count += 1
        self.last_roll_stamp = stamp

    def pose_input(self, stamp, position, quaternion, frame, child, mono):
        try:
            p, q = np.asarray(position, float), np.asarray(quaternion, float)
            if frame != self.s['fixed_frame'] or child != self.s['body_frame']:
                raise ValueError('odometry_frame_mismatch')
            if p.shape != (3,) or q.shape != (4,) or not np.isfinite(p).all() or not np.isfinite(q).all() or abs(np.linalg.norm(q)-1.) > .01:
                raise ValueError('invalid_odometry')
            if not self.pose_clock.valid(mono):
                self.floor_samples.clear()
                self._break_review()
            self.pose_clock.observe(stamp, frame, mono)
            jump = self.pose is not None and np.linalg.norm(p-self.pose['position']) > 1.
            if self.start_zone_centre is not None and (
                    jump or np.linalg.norm(p[:2]-self.start_zone_centre) > self.start_zone_radius):
                self.start_zone_centre = None
            self._window_motion(p, jump, mono)
            self.pose = dict(stamp=stamp, position=p.copy(), quaternion=q.copy())
            if self.remote_start:
                if jump:
                    self.pose_history.clear()
                self.pose_history.append((mono, self.pose_clock.deadline, p[:2].copy()))
            if self.floor_z is not None and self.area_centre is None:
                self.area_centre = p[:2].copy()
                self.floor_pose = p.copy()
                self.ground_anchor = np.r_[self.area_centre,self.floor_z]
            return True
        except ValueError as exc:
            self.start_zone_centre = None
            self._break_review()
            self.pose_history.clear()
            self.floor_samples.clear()
            self.pose_clock.invalidate(str(exc)); self.last_error = str(exc)
            return False

    def cloud_input(self, stamp, points, frame, mono, voxel_size=None, *, executor=None):
        try:
            # ROS can deliver a queued cloud from before the floor/pose reset
            # in the same processing batch. Do not restore old evidence.
            if mono <= self.reset_mono:
                raise ValueError('waiting_for_voxels_after_area_reset')
            if frame != self.s['fixed_frame']:
                raise ValueError('voxel_frame_mismatch')
            a = np.asarray(points, float)
            if a.ndim != 2 or a.shape[1] != 3 or len(a) > 1000000:
                raise ValueError('invalid_voxel_array')
            if not np.isfinite(a).all() or np.any(np.abs(a) > 1e5):
                raise ValueError('nonfinite_or_unbounded_voxel')
            if self.floor_samples and (not self.voxel_clock.valid(mono)
                                       or stamp-self.source_stamp > self.s['input_timeout_s']):
                self.floor_samples.clear()
            if not self.voxel_clock.valid(mono):
                self._break_review()
            target = self._roll_target(stamp, mono)
            anchor = self.ground_anchor
            if (target is not None and self.next_anchor is not None and self.voxel_clock.valid(mono)
                    and abs(self.pose['stamp']-self.source_stamp) <= self.s['max_pair_skew_s']):
                anchor = self.next_anchor
            # Keep the published deadline tied to the published layers.
            clock = copy(self.voxel_clock)
            try:
                clock.observe(stamp, frame, mono)
            except ValueError:
                self.voxel_clock.restart_required |= clock.restart_required
                raise
            if not clock.valid(mono):
                raise ValueError('native_input_timeout')
            current_size, retained_size = self.current_voxel_size, self.voxel_size
            verified = self.voxel_size_verified
            if voxel_size is not None:
                if not math.isfinite(voxel_size) or not .005 <= voxel_size <= 1:
                    raise ValueError('invalid_voxel_size')
                if current_size != voxel_size:
                    self.floor_samples.clear()
                    self.voxel_clock.invalidate()
                current_size = float(voxel_size)
                if not verified and not (self.hazard_stamps or self.voxel_obstacles or self.low_returns):
                    retained_size = current_size
                    verified = True
                else:
                    retained_size = max(retained_size, current_size)
            if self.floor_z is None or self.area_centre is None:
                self.voxel_clock, self.source_stamp = clock, stamp
                self.received_points = len(a)
                self.current_voxel_size, self.voxel_size = current_size, retained_size
                self.voxel_size_verified = verified
                if self.floor_source == 'searching':
                    self._initialize_floor(a, stamp)
                else:
                    self.voxel_clock.invalidate()
                    self.last_error = 'click_floor_to_declare_flat_test_area'
                return False
            update = _CloudUpdate(
                self.s, clock, mono, self.generation, self.area_centre if target is None else target[:2],
                target, anchor, self.pose, self.pose_clock.valid(mono), self.floor_z,
                current_size, retained_size, verified, voxel_size, self.fit_trace.get("planes"))
            if executor is not None:
                return executor.submit(update.fit, a)
            return self.commit_cloud(update.fit(a), mono)
        except ValueError as exc:
            self._reject_cloud(exc)
            return False

    def _reject_cloud(self, exc):
        self.floor_samples.clear()
        self._break_review()
        self.voxel_clock.invalidate()
        self.last_error = str(exc)

    def commit_cloud(self, update, now):
        """Only the planner thread publishes layers and their original lease."""
        if update.generation != self.generation or update.mono <= self.reset_mono:
            return False
        try:
            if not update.clock.valid(now):
                raise ValueError('native_input_timeout')
            stamp = update.clock.last
            self.ground_fit = update.ground_fit
            hazards = update.obstacles | update.low_returns
            if update.target is not None:
                self._commit_roll(update.target, update.anchor, update.reach, stamp, hazards)
            else:
                self._retire_voxels(hazards)
            if 'compute_ms' in self.ground_fit:
                self.fit_samples.append(self.ground_fit['compute_ms'])
                self.ground_fit['compute_p95_ms'] = float(np.quantile(self.fit_samples,.95))
                self.ground_fit['compute_samples'] = len(self.fit_samples)
            self.voxel_clock = update.clock
            self.source_stamp = stamp
            self.current_voxel_size = update.current_voxel_size
            self.voxel_size = update.voxel_size
            self.voxel_size_verified = update.verified
            self.next_anchor = update.next_anchor
            self.fit_trace = update.fit_trace
            self.ground_band = update.ground_band
            self.out_of_envelope_points = update.out_of_envelope_points
            self.ground_points = update.ground_points
            self._projection = None
            self.display_returns = update.display_returns
            a = self.display_returns[0]
            self.received_points = len(a)
            self.ground = update.ground
            self.ground_index = update.ground_index
            self.low_returns = update.low_returns
            self.voxel_obstacles = update.obstacles
            if self.s['history_ground_review'] and self.s.get('use_latest_voxel_snapshot'):
                self._prepare_review(a,stamp,update.mono,hazards,update.measured_size)
            if self.scan:
                self.obstacles = set(self.scan.hits)
            elif self.s.get('use_latest_voxel_snapshot',False):
                self.obstacles = update.obstacles
            else:
                self.obstacles.update(update.obstacles)
            self.last_error = None
            return True
        except ValueError as exc:
            self._reject_cloud(exc)
            return False

    def _local_refresh(self, out, guide, position, yaw, origin, grid, xy, inside,
                       voxel_obstacles, hazards):
        # The old lookahead point is guidance only. Each candidate needs a centre
        # check (including unknown/clearance) AND a full factory-voxel sweep.
        target,until = guide
        res = self.s['grid_resolution_m']
        if np.linalg.norm(target-position) <= res:
            return
        cfg = dict(self.s,candidate_max_speed_mps=min(LOCAL_MAX_FORWARD,self.s['candidate_max_speed_mps']))
        def centre(v,w):
            return arc_block(grid,origin,res,position,yaw,v,w,cfg['sweep_horizon_s'])
        def evaluate(v,w,error):
            return check_sweep(cfg,position,yaw,v,w,error,self.voxel_size,
                xy=xy,inside=inside,voxel_obstacles=voxel_obstacles)
        before = time.monotonic()
        sweep,visual,pursuit = select_arc(cfg,[position,target],position,yaw,hazards,
            evaluate,voxel_size=self.voxel_size,centre_block=centre)
        out['pursuit'] = pursuit
        review = out['route_review']
        review['local_ms'] = round((time.monotonic()-before)*1000,3)
        if sweep['state'] == 'no_progress':
            review['wait'] = 'no_local_arc'
            return
        sweep['compute_ms'] = review['local_ms']
        out.update(sweep=sweep,sweep_visual=visual)
        if sweep['state'] != 'clear' or sweep['first_block'] is not None:
            out['reason'] = 'sweep_'+sweep['state']
            return
        v,w = sweep['requested_candidate']
        review.update(wait='local_refresh',arc_travel_m=v*cfg['sweep_horizon_s'])
        out.update(reason='local_arc_checked',candidate=[v,w],arc_grid_clear=True,
                   guide_until=until,goal_selection='local_arc')
        # Draw only the checked segment, never the unverified line to the lookahead point.
        out['path'] = [list(integrate_twist(position,yaw,v,w,t)[0])+
            [self.floor_z+self.voxel_size*.5+.04] for t in np.linspace(0,cfg['sweep_horizon_s'],9)]
        out['planned_distance_m'] = v*cfg['sweep_horizon_s']

    def _start_review_cells(self):
        """A+B candidates before applying the whole-cell circle and clearance."""
        if (not self.scan or not self.remote_start or self.zone_press is None
                or self.zone_error is not None or self.start_zone_centre is None
                or self.ground_fit['state'] != 'connected'):
            return None
        # Only the pending re-observation can be waived. Require a connected
        # factory floor now, with no concurrent conflict from either stream.
        return self.scan.unverified.intersection(self.ground).difference(
            self.voxel_obstacles, self.low_returns, self.scan.unknown, self.scan.hits)

    def _project_evidence(self, shape, origin, res, radius):
        # Only the measured layers are reusable. A new cloud or area reset
        # clears the cache. A rolling grid may also move within one cloud.
        key = tuple(origin)
        if self._projection is not None and self._projection[0] == key:
            return self._projection[1]
        yy, xx = np.indices(shape)
        xy = origin+np.stack((xx+.5,yy+.5),axis=-1)*res
        inside = np.linalg.norm(xy-self.area_centre,axis=-1) <= radius-res*math.sqrt(.5)
        origin_cell = np.rint(origin/res).astype(int)
        def project(cells, indices=None):
            mask = np.zeros_like(inside)
            if cells:
                c = (indices if indices is not None else np.asarray(list(cells), int)) - origin_cell
                keep = (c>=0).all(axis=1) & (c<shape[::-1]).all(axis=1)
                mask[c[keep,1], c[keep,0]] = True
            return mask

        ground = project(self.ground,self.ground_index) & inside
        obstacle = project(self.obstacles)
        # Keep the latest factory snapshot separate from the route mask,
        # which can contain only scan hits or accumulated preview evidence.
        voxel_obstacles = (obstacle if self.obstacles is self.voxel_obstacles
                           else project(self.voxel_obstacles))
        if self.scan:
            structure = project(self.scan.unverified)
            pending = self._start_review_cells()
            review = project(pending) if pending is not None else None
            empty = np.zeros_like(inside)
            return (xy, inside, ground & ~structure, obstacle, empty, empty, set(),
                    structure, voxel_obstacles, review)
        low = project(self.low_returns)
        # Missing occupancy is not a clearing observation. Keep its clearance
        # until reset, but distinguish it from an obstacle in this snapshot.
        missing = self.hazard_stamps.keys() - self.obstacles - self.low_returns
        unresolved = project(missing)
        layers = (xy, inside, ground, obstacle, low, unresolved, missing,
                  np.zeros_like(inside), voxel_obstacles, None)
        self._projection = key, layers
        return layers

    def snapshot(self, mono, *, planner=None, preview_target_xy=None):
        # Acoustic preview owns a separate engine. Its target is already in
        # odom, is never latched here and must not enter a handoff session.
        if preview_target_xy is not None:
            if self.remote_start or planner is not None or self.direction is not None or self.goal is not None:
                raise ValueError('exclusive_preview_target_required')
            preview_target_xy = np.asarray(preview_target_xy, dtype=float)
            if preview_target_xy.shape != (2,) or not np.isfinite(preview_target_xy).all():
                raise ValueError('invalid_preview_target')
        self.corridor_sample = None
        if planner is not None:
            planner.refresh = None
        started = time.monotonic()
        res, radius = self.s['grid_resolution_m'], self.s['preview_radius_m']
        n = 2*math.ceil(radius/res)+1
        pos = self.pose['position'] if self.pose else np.zeros(3)
        origin = np.floor(pos[:2]/res)*res-(n//2)*res
        grid = np.full((n,n), -1, np.int8)
        out = dict(valid=False, reason=self.last_error or 'waiting_for_native_inputs', frame=self.s['fixed_frame'],
                   source_stamp=self.source_stamp, origin=origin, resolution=res, grid=grid,
                   roll_pending=self.roll_since is not None, roll_count=self.roll_count,
                   last_roll_stamp=self.last_roll_stamp,
                   path=[], candidate=[0.,0.], goal=None, floor_z=self.floor_z,
                   floor_source=self.floor_source, floor_confirmation_frames=len(self.floor_samples),
                   pose=self.pose, obstacle_cells=len(self.obstacles), assumption='ground_candidates_with_declared_start',
                   ground_model=self.s['ground_model'],
                   planned_distance_m=None, ground_coverage_ratio=None,
                   sweep=dict(state='not_checked'), sweep_visual=None,
                   start_clearance_override=False, start_clearance_cells=0,
                   start_zone_radius_m=self.start_zone_radius,
                   start_zone_pressed_at=self.zone_press, start_zone_error=self.zone_error,
                   start_zone_centre_xy=(self.start_zone_centre.tolist() if self.start_zone_centre is not None else None),
                   terrain_analysis_enabled=False, free_space_verified=False, traversability_suitable_for_control=False,
                   assumed_self_mask_radius_m=self.s.get('preview_assumed_self_radius_m',0.),
                   motion_commands_sent=0, start_assumed_safe=self.s.get('start_assumed_safe',False),
                   footprint_shape=self.s.get('footprint_shape','circle'), body_reference_verified=False,
                   goal_distance_m=self.s['goal_distance_m'], map_radius_m=radius,
                   candidate_limits=dict(speed_mps=self.s['candidate_max_speed_mps'],yaw_rps=self.s['candidate_max_yaw_rps']))
        if self.restart_required or self.voxel_clock.restart_required or self.pose_clock.restart_required:
            out['reason'] = 'source_or_pose_jump_restart_required'; return out
        if not self.pose_clock.valid(mono) or not self.voxel_clock.valid(mono):
            self._break_review()
            if self.floor_source == 'searching' and self.last_error in (
                    'auto_floor_confirming','auto_floor_no_support'):
                self.floor_samples.clear()
                out.update(reason='auto_floor_waiting_for_fresh_pair',floor_confirmation_frames=0)
                return out
            out['reason'] = self.last_error or 'native_input_timeout'; return out
        if self.floor_z is None or self.area_centre is None:
            out['reason'] = self.last_error or 'click_floor_to_declare_flat_test_area'; return out
        if abs(self.source_stamp-self.pose['stamp']) > self.s['max_pair_skew_s']:
            self._break_review()
            out['reason'] = 'voxel_odometry_time_mismatch'; return out
        if self.scan:
            error = self.scan.fuse(self,mono,out)
            if error:
                self._break_review()
                out['reason'] = error
                return out
        else:
            self._review_history()
        out['history_cleared_total'] = self.history_cleared
        out['history_reviewing'] = len(self.review_progress)
        (xy, inside, ground, obstacle, low, unresolved, missing, structure,
         voxel_obstacles, review) = self._project_evidence(grid.shape, origin, res, radius)
        uncertain = (low | unresolved) & ~obstacle
        occupied_or_outside = obstacle | uncertain | ~inside
        margin = self.s['robot_radius_m']+self.s['collision_margin_m']+(self.voxel_size+res)*math.sqrt(.5)
        if self.s.get('footprint_shape')=='rectangle':
            yaw=Rotation.from_quat(self.pose['quaternion']).as_euler('xyz')[2]
            extra=self.s['collision_margin_m']+(self.voxel_size+res)*math.sqrt(.5)
            length=self.s['robot_length_m']/2+extra; width=self.s['robot_width_m']/2+extra
            k=int(math.ceil(math.hypot(length,width)/res))
            ky,kx=np.mgrid[-k:k+1,-k:k+1]
            bx=(kx*math.cos(yaw)+ky*math.sin(yaw))*res
            by=(-kx*math.sin(yaw)+ky*math.cos(yaw))*res
            # Keep the original rectangular boundary exclusion. A* must not
            # impose today's yaw on every future point along a turning route.
            boundary=(abs(bx)<=length)&(abs(by)<=width)
            kernel=route_hazard_kernel(self.s,kx*res,ky*res,self.voxel_size)
            blocked=binary_dilation(obstacle | uncertain,structure=kernel)
            blocked |= binary_dilation(~inside,structure=boundary,border_value=1)
            margin=min(self.s['robot_length_m'],self.s['robot_width_m'])/2+extra
        else:
            clearance = distance_transform_edt(np.pad(~occupied_or_outside,1))[1:-1,1:-1]*res
            blocked = clearance <= margin
        grid[ground & ~blocked] = 0
        grid[inside & blocked & ~uncertain] = 50
        grid[inside & obstacle] = 100
        clearance_start = np.zeros_like(inside)
        if self.s.get('start_assumed_safe',False):
            start_cell=np.floor((pos[:2]-origin)/res).astype(int)
            clearance_start[start_cell[1],start_cell[0]]=True
        rectangular_start = self.s.get('start_assumed_safe',False) and self.s.get('footprint_shape')=='rectangle'
        if rectangular_start:
            dx,dy=xy[:,:,0]-pos[0],xy[:,:,1]-pos[1]
            # Keep the separate route-only clearance exception centre-based.
            bx=dx*math.cos(yaw)+dy*math.sin(yaw)
            by=-dx*math.sin(yaw)+dy*math.cos(yaw)
            clearance_start |= (abs(bx)<=self.s['robot_length_m']/2)&(abs(by)<=self.s['robot_width_m']/2)
        if self.start_zone_radius:
            # This tentative centre exists only in this snapshot. Never move
            # the real circle or substitute a preview for a failed A+B press.
            declared = np.zeros_like(inside)
            centre = self.start_zone_centre
            if preview_target_xy is not None:
                centre = pos[:2]
                out['preview_start_xy'] = centre.tolist()
            if (self.remote_start and self.zone_press is None and centre is None
                    and self.direction is not None and mono <= self.direction[1]):
                centre = pos[:2]
                out['preview_start_xy'] = centre.tolist()
            if centre is not None:
                cx, cy = centre
                declared = start_zone_contains(xy[:,:,0]-cx, xy[:,:,1]-cy, res, self.start_zone_radius)
                if self.start_zone_centre is not None:
                    out['start_zone_unknown_cells'] = int((structure & declared).sum())
                declared &= inside & ~obstacle & ~uncertain
        elif rectangular_start:
            declared = initial_body_overlap(self.s,dx,dy,yaw)
        else:
            declared = clearance_start
        if self.scan:
            if review is not None:
                # Temporary departure permission only. Do not restore scan
                # support, promote a goal, or clear the underlying evidence.
                waived = review & declared & ~blocked
                structure &= ~waived
                out['start_zone_review_waived_cells'] = int(waived.sum())
            declared = declared & ~structure
            clearance_start &= ~structure
            grid[inside & structure] = -1
        assumed_start = declared & inside & ~ground & ~blocked
        grid[assumed_start] = 0
        area_cells = int(inside.sum())
        ground_cells = int(ground.sum())
        out.update(valid=True, reason='waiting_for_goal', grid=grid,
                   assumed_start=assumed_start, uncertain=(uncertain | structure) & inside,
                   ground_band_m=self.ground_band, ground_observed_cells=ground_cells, ground_fit=self.ground_fit,
                   ground_coverage_ratio=ground_cells/area_cells if area_cells else None,
                   ground_obstacle_overlap_cells=int((ground & obstacle).sum()),
                   low_return_cells=int((inside & low).sum()), unresolved_cells=int((inside & unresolved).sum()),
                   oldest_unresolved_snapshot_gap_s=(self.source_stamp-min(map(self.hazard_stamps.get,missing))
                                                     if missing else None),
                   assumed_start_cells=int(assumed_start.sum()), unknown_cells=int((inside & (grid==-1)).sum()),
                   assumed_usable_cells=int(np.sum(grid==0)), blocked_cells=int(np.sum(grid>=50)), observed_obstacle_cells=int(np.sum(grid==100)), inflated_cells=int(np.sum(grid==50)),
                   footprint_inflation_m=margin)
        target = self.goal
        directional = self.direction is not None or preview_target_xy is not None
        if preview_target_xy is not None:
            target = preview_target_xy
            axis = target-pos[:2]
            norm = np.linalg.norm(axis)
            if norm <= res:
                out.update(reason='direction_goal_reached', goal=target.tolist())
                return out
        elif self.direction is not None:
            vector, expiry = self.direction
            if mono > expiry:
                out['reason'] = 'direction_expired'; return out
            axis = Rotation.from_quat(self.pose['quaternion']).as_matrix()[:2,:2]@vector
            norm = np.linalg.norm(axis)
            if norm < .1:
                out['reason'] = 'invalid_body_heading'; return out
            target = pos[:2]+axis/norm*self.s['goal_distance_m']
            if self.latch_direction_goal:
                # The keypad repeats a body-relative vector. Reprojecting it on
                # every turn would keep a side target perpetually to one side.
                target = self.direction_waypoint(pos[:2],axis/norm,
                    planner is not None and planner.tracking and self.zone_press is not None
                    and self.zone_error is None)
                out['rolling_direction_goal'] = self.s['rolling_direction_goal']
                out['direction_target'] = target.tolist()
                if self.direction_command is not None:
                    out['command_id'] = self.direction_command[1]
                axis = target-pos[:2]
                norm = np.linalg.norm(axis)
                if norm <= res:
                    out.update(reason='direction_goal_reached', goal=target.tolist())
                    return out
        if target is None:
            return out
        out['goal'] = target.tolist()
        start, goal = [tuple(np.floor((p-origin)/res).astype(int)) for p in (pos[:2],target)]
        def evidence(cell):
            x,y=cell
            if not (0 <= x < n and 0 <= y < n and inside[y,x]):
                return 'outside'
            if obstacle[y,x]:return 'obstacle'
            if structure[y,x]:return 'structure_unknown'
            if low[y,x]:return 'low_return'
            if unresolved[y,x]:return 'unresolved'
            if blocked[y,x]:return 'clearance'
            if assumed_start[y,x]:return 'assumed_start'
            return 'ground_candidate' if ground[y,x] else 'unknown'
        out['start_evidence'] = evidence(start)
        out['requested_goal_evidence'] = evidence(goal)
        reach = math.hypot(length,width) if self.s.get('footprint_shape')=='rectangle' else margin
        departure = clearance_departure(grid, start, clearance_start, inside, res, reach)
        if departure is not None:
            out.update(start_clearance_override=True, start_clearance_cells=int(departure.sum()))
        # Tracking owns the latest pose and all safety checks. Only immutable
        # search inputs go to the planner, and only geometry can come back.
        use_reference = (planner is not None and self.direction is not None
                         and self.zone_press is not None and self.zone_error is None
                         and departure is None and self.latch_direction_goal)
        key = (self.generation,self.zone_press,(tuple(target),self.direction_command),self.voxel_size,
               planner.epoch if planner is not None else None)
        request = dict(key=key,mono=mono,stamp=self.source_stamp,settings=self.s,
                       origin=origin,xy=xy,pos=pos,target=target,grid=grid,blocked=blocked,
                       ground=ground,hazards=obstacle | uncertain,start=start,goal=goal,
                       departure=departure,evidence=out['requested_goal_evidence'],
                       directional=directional,latch=self.latch_direction_goal,
                       axis=axis if directional else None, norm=norm if directional else None)
        ref = planner.poll(key,mono) if use_reference else None
        reuse = {}
        suffix = ref.validated_suffix(start,origin,res,grid,ground,report=reuse) if ref else None
        # Never run a full search on the live safety loop. An unverified
        # route can yield a wait before ownership, never a motion permit.
        if use_reference and suffix is None:
            out['route_review'] = reuse
            if ref is None:
                reuse['reason'] = 'no_matching_reference'
            elif 'cell' in reuse:
                reuse['evidence'] = evidence(reuse['cell'])
            if planner.failure is not None:
                reuse['reason'] = planner.failure['reason']
                if reuse['reason'] not in ('planning_timeout','no_reachable_forward_goal',
                                            'no_collision_free_route'):
                    out.update(planner.failure['fields'],reason=reuse['reason'])
                    return out
                # A no-route verdict requires zero while we retry. Never use
                # a local proposal to override it.
                if reuse['reason'] != 'planning_timeout':
                    if planner.tracking:
                        planner.request(request)
                        out.update(reason='route_pending',route_retry=reuse['reason'])
                    else:
                        out.update(planner.failure['fields'],reason=reuse['reason'])
                    return out
            planner.request(request)
            out['reason'] = 'route_pending'
            if ref is not None and len(ref.cells)<2:
                out['reason'] = 'route_only_or_at_goal'
                return out
            guide = planner.local_guide(key,mono)
            if (guide is not None and self.ground_fit['state']=='connected'
                    and out['start_evidence'] in ('assumed_start','ground_candidate')
                    and reuse['reason'] in ('no_matching_reference','diagonal_blocked',
                                            'cell_blocked','goal_no_ground','planning_timeout')):
                out['tracking_started'] = mono
                self._local_refresh(out,guide,pos[:2],yaw,origin,grid,xy,inside,
                                    voxel_obstacles,xy[obstacle | uncertain])
                return out
            prior = planner.transition(key,mono,start,origin,res,grid,ground,pos[:2],yaw,self.s,reuse)
            if 'arc_cell' in reuse:
                reuse['arc_evidence'] = evidence(reuse['arc_cell'])
            if prior and self.ground_fit['state']=='connected':
                sweep,visual = check_sweep(self.s,pos[:2],yaw,*prior,self.voxel_size,
                    xy=xy,inside=inside,voxel_obstacles=voxel_obstacles)
                out.update(sweep=sweep,sweep_visual=visual)
                if sweep['state']=='clear' and sweep['first_block'] is None:
                    out['reason'] = 'replan_check_clear' if reuse['same_command'] else 'retarget_check_clear'
                else:
                    out['reason'] = 'sweep_'+sweep['state']
            return out
        if planner is not None and planner.tracking and not use_reference:
            out['reason'] = ('start_clearance_route_only' if departure is not None
                             else 'missing_live_direction')
            return out
        if suffix is not None:
            route = suffix.tolist()
            goal = tuple(route[-1])
            reason = 'obstacle_only_path_preview'
            out.update(goal_selection=ref.selection,desired_goal=target.tolist(),
                       reference_age_ms=round(1000*(mono-ref.started),2),
                       reference_stamp=ref.stamp,search_ms=0.,route_reused=True,
                       centering=dict(changed=False,compute_ms=0.))
            if ref.selection=='reachable_local':
                out['goal'] = (origin+(suffix[-1]+.5)*res).tolist()
            if mono-ref.started>=.19:
                planner.refresh = request
            result = planner.diagnostics
            if (result and ref.stamp==self.source_stamp and len(route)==len(ref.cells)
                    and tuple(route[0])==ref.cells[0]
                    and np.array_equal(origin,ref.origin)):
                fields = result['fields']
                out.update(edt=fields['edt'],route_metrics=fields['route_metrics'],
                           centering=fields['centering'])
            else:
                result = None
        else:
            # Standalone preview or a non-driving departure diagnostic.
            result = _search_reference(**request)
            out.update(result['fields'],route_reused=False)
            route = result['reference'].cells
            goal,reason = result['goal'],result['reason']
        if result is not None:
            self.corridor_sample = dict(start=tuple(map(int,start)), goal=tuple(map(int,goal)),
                penalty=result['penalty'], departure=departure, selected=out['route_metrics'],
                selection=out.get('goal_selection','desired'), requested_xy=target.tolist(),
                low=low, unresolved=unresolved, inside=inside)
        if route:
            path = [list(origin+(np.asarray(c)+.5)*res)+[self.floor_z+self.voxel_size*.5+.04] for c in route]
            out['path'] = path
            out['planned_distance_m'] = float(np.linalg.norm(np.asarray(path[-1][:2])-pos[:2]))
            if len(path)>1:
                if self.s.get('footprint_shape')=='rectangle':
                    sweep_start = time.monotonic()
                    def evaluate(v, w, error):
                        return check_sweep(
                            self.s, pos[:2], yaw, v, w, error, self.voxel_size,
                            xy=xy, inside=inside, voxel_obstacles=voxel_obstacles)
                    # Safety checks run on scan arrivals and a 30 Hz timer.
                    # Between 20 Hz steering updates, revalidate the suffix
                    # and sweep the exact twist again from the newest pose.
                    last = planner.dispatched if use_reference and planner.tracking else None
                    if (last and last[0] is ref and 0 <= mono-last[1] < .05
                            and last[2][0] > 0):
                        _,tracking_started,twist,pursuit = last
                        sweep,visual = evaluate(*twist,pursuit['bearing_rad'])
                        out.update(tracking_rechecked=True,tracking_started=tracking_started)
                    if (not out.get('tracking_rechecked') or
                            (sweep['state']=='blocked' and sweep['first_block'] is not None
                             and sweep['first_block']['sample_s']>0)):
                        out['tracking_rechecked'] = False
                        sweep, visual, pursuit = select_arc(
                            self.s, path, pos[:2], yaw, xy[obstacle | uncertain], evaluate,
                            voxel_size=self.voxel_size)
                        out['tracking_started'] = mono
                    out['pursuit'] = pursuit
                    # Forward only the exact twist checked by the selected sweep.
                    speed, rate = sweep.get('requested_candidate', (0.,0.))
                    sweep['compute_ms'] = (time.monotonic()-sweep_start)*1000
                    hit = sweep['first_block']
                    if hit is not None:
                        cell = tuple(np.floor(np.asarray(hit['cell_xy'])/res).astype(int))
                        # Diagnostic only. An A+B declaration never masks a
                        # swept voxel or a boundary violation.
                        ix, iy = cell - np.rint(origin/res).astype(int)
                        hit['declared'] = bool(hit['kind']!='outside' and declared[iy,ix])
                        hit['voxel_hit'] = cell in self.voxel_obstacles
                        hit['refinement'] = refinement_status(self.fit_trace,cell)
                        if hit['refinement']=='rejected':
                            hit['refinement_detail'] = refinement_rejection(self.fit_trace,cell)
                        hit['ground_observed'] = cell in self.ground
                        if self.scan:
                            hit['deskewed_hit'] = cell in self.scan.hits
                            if cell in self.scan.unverified:
                                hit['unknown_reason'] = self.scan.unknown_reason(self,cell)
                                hit['ground_scan_frames'] = len(self.scan.support.get(cell,()))
                        if hit['kind']=='unresolved':
                            hit['history_reviewable'] = cell in self.reviewable
                            hit['history_frames'] = self.review_progress.get(cell,(0,))[0]
                            hit['history_mixed'] = cell in self.mixed_columns
                            hit['history_reason'] = self.history_reason(cell)
                    out.update(sweep=sweep, sweep_visual=visual)
                    if sweep['state']!='clear':
                        reason = 'sweep_'+sweep['state']
                else:
                    # Legacy circular preview has no motion link.
                    delta = np.asarray(path[1][:2])-pos[:2]
                    axis = Rotation.from_quat(self.pose['quaternion']).as_matrix()[:2,0]
                    error = math.atan2(delta[1],delta[0])-math.atan2(axis[1],axis[0])
                    error = math.atan2(math.sin(error),math.cos(error))
                    speed = self.s['candidate_max_speed_mps']*math.cos(error) if abs(error)<.7 else 0.
                    rate = float(np.clip(1.6*error,-self.s['candidate_max_yaw_rps'],self.s['candidate_max_yaw_rps']))
                    out['sweep']['state'] = 'circle_mode'
                if preview_target_xy is not None:
                    if reason == 'obstacle_only_path_preview':
                        reason = 'acoustic_path_preview'
                elif 'preview_start_xy' in out:
                    if reason == 'obstacle_only_path_preview':
                        reason = 'preview_waiting_for_ab'
                elif departure is None and out['sweep']['state'] in ('clear','circle_mode'):
                    out['candidate'] = [speed, rate]
                elif departure is not None and reason=='obstacle_only_path_preview':
                    reason = 'start_clearance_route_only'
        out['reason'] = reason
        if not route:
            out['route_diagnostic']=route_diagnostics(grid,start,goal,origin,res,departure=departure,brief=self.remote_start)
        self.compute_samples.append((time.monotonic()-started)*1000)
        out['planning_p95_ms'] = float(np.quantile(self.compute_samples,.95))
        return out
