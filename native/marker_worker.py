"""Expensive RViz layers, isolated from DDS and the private motion link."""
import json
import multiprocessing
from queue import Empty, Full
import time

import numpy as np

DISPLAY_PERIOD = .4
PLAN_VISUAL_FIELDS = (
    'valid', 'floor_z', 'resolution', 'origin', 'grid', 'uncertain', 'assumed_start',
    'start_zone_centre_xy', 'start_zone_radius_m', 'sweep_visual', 'sweep',
)


class MarkerWorker:
    """Only local immutable snapshots cross the queue. Never wait for a render."""

    def __init__(self, layer):
        # Never fork an initialized ROS/DDS process or pass the handoff socket.
        ctx = multiprocessing.get_context('spawn')
        self.frames = ctx.Queue(maxsize=1)
        self.frames.cancel_join_thread()
        self.process = ctx.Process(target=_run, args=(layer, self.frames), daemon=True)
        self.process.start()
        self.drops = 0

    def offer(self, *frame):
        try:
            self.frames.put_nowait(frame)
        except Full:
            self.drops += 1

    def close(self):
        self.frames.close()
        if self.process.is_alive():
            self.process.terminate()
        self.process.join(timeout=1.)


def corridor_report(data, sample):
    """Compare two constrained paths on the same strict grid, never for control."""
    from native.obstacle_plan import astar, route_metrics
    from scipy.ndimage import label
    grid, res = data['grid'], data['resolution']
    origin = np.asarray(data['origin'])
    start, goal = sample['start'], sample['goal']
    def world(cell):
        return (origin+(np.asarray(cell)+.5)*res).tolist()
    result = dict(start_xy=world(start),goal_xy=world(goal),requested_xy=sample['requested_xy'],
                  goal_selection=sample['selection'],selected=sample['selected'])
    h,w = grid.shape
    if any(not (0<=x<w and 0<=y<h) for x,y in (start,goal)):
        return dict(result,state='outside_grid')
    dx,dy = goal[0]-start[0], goal[1]-start[1]
    span = np.hypot(dx,dy)
    if span < 1:
        return dict(result,state='at_goal')
    yy,xx = np.indices(grid.shape)
    along = ((xx-start[0])*dx+(yy-start[1])*dy)/span
    lateral = np.abs((xx-start[0])*dy-(yy-start[1])*dx)/span*res
    band = lateral <= .25
    blocked = grid != 0
    def compare(excluded):
        mask = blocked | excluded
        # Strict diagonals require both side cells, so four-connectivity
        # remains exact even when the diagnostic search times out.
        components,_ = label(~mask)
        a,b = components[start[1],start[0]],components[goal[1],goal[0]]
        if not a or a != b:
            return dict(connected=False,reason='disconnected',metrics=None)
        route,reason = astar(mask,start,goal,.08,penalty=sample['penalty'])
        return dict(connected=True,reason=reason,metrics=route_metrics(route,sample['penalty'],res))

    # Record the first blocked cell along the direct segment, including
    # corner neighbours that would veto an A* diagonal.
    hit = None
    prev = start
    for i in range(max(abs(dx),abs(dy))+1):
        f = i/max(abs(dx),abs(dy))
        x,y = start[0]+round(dx*f),start[1]+round(dy*f)
        for a,b in ((x,prev[1]),(prev[0],y),(x,y)):
            if not blocked[b,a]:
                continue
            if not sample['inside'][b,a]:kind='outside'
            elif grid[b,a]==100:kind='obstacle'
            elif sample['low'][b,a]:kind='low_return'
            elif sample['structure'][b,a]:kind='structure_unknown'
            elif grid[b,a]==50:kind='clearance'
            else:kind='unknown'
            hit = dict(kind=kind,cell_xy=world((a,b)),cell=[a,b])
            break
        if hit is not None:break
        prev=(x,y)
    result.update(first_line_block=hit,band_half_width_m=.25)
    if sample['departure'] is not None:
        return dict(result,state='departure_exception_not_compared')
    result['middle'] = compare(~band)
    # Force a distinct bypass at the segment midpoint. A two-cell-thick
    # cross section cannot be jumped by one diagonal step.
    if span > 4:
        result['bypass'] = compare(band & (np.abs(along-span*.5)<=1.))
    return result


def _run(layer, frames):
    import rospy
    from std_msgs.msg import Header
    from visualization_msgs.msg import Marker, MarkerArray

    rospy.init_node('go2_' + layer + '_markers', disable_signals=True)
    if layer == 'voxel':
        from native.voxel_ros import voxel_marker
        cubes = rospy.Publisher('/go2/native/voxel_cubes', Marker, queue_size=1)
        pubs = {'cubes': cubes}
    else:
        prefix = '/go2/obstacle_preview/'
        pubs = dict(map=rospy.Publisher(prefix+'map', Marker, queue_size=1),
                    sweep=rospy.Publisher(prefix+'sweep', MarkerArray, queue_size=1))

    next_corridor = 0.
    due = 0.
    pending = None
    while not rospy.is_shutdown() and multiprocessing.parent_process().is_alive():
        # Drain while rate-limited, overwriting the pending frame with the latest.
        delay = due - time.monotonic()
        if pending is None or delay > 0:
            try:
                pending = frames.get(timeout=.2 if pending is None else min(.2, delay))
            except Empty:
                pass
            continue
        received, frame, stamp, size, data = pending
        pending = None
        due = time.monotonic() + DISPLAY_PERIOD
        if layer == 'plan' and 'corridor' in data and received >= next_corridor:
            next_corridor = received+1.
            path,sample = data.pop('corridor')
            try:
                report = corridor_report(data,sample)
                report.update(plan_start=received,source_stamp=stamp)
                with open(path,'a') as stream:
                    stream.write(json.dumps(report,allow_nan=False)+'\n')
            except Exception as exc:
                # A failed diagnostic must not take down RViz or planning.
                rospy.logwarn_throttle(10.,'corridor diagnostic: %s'%exc)
        if not any(pub.get_num_connections() for pub in pubs.values()):
            continue
        header = Header(frame_id=frame, stamp=rospy.Time.from_sec(stamp))
        if layer == 'voxel':
            valid = data is not None and time.monotonic()-received < 1.
            cubes.publish(voxel_marker(data if valid else [], header, size, valid=valid))
        else:
            if time.monotonic()-received >= .6:
                data.update(valid=False, sweep_visual=None)
            _render_plan(pubs, header, size, data)


def display_samples(source):
    """Copy only current in-area evidence. Retained hazard cells have no live top."""
    if source is None:
        return None
    xyz, ground, collision, low, inside, half = source
    return xyz[inside & ground], xyz[inside & (collision | low)], half


def risk_heights(snap, voxel_size):
    """Marker centre Z only. Keep obstacle tops out of nearby floor estimates."""
    from scipy.ndimage import maximum_filter
    shape = snap['grid'].shape
    samples = snap.get('display_samples')
    if samples is None:
        return np.full(shape, snap['floor_z'] + voxel_size*.5 + .02)
    ground, hazards, half = samples
    res = snap['resolution']
    offset = np.rint(snap['origin']/res).astype(int)

    def highest(points):
        z = np.full(shape, -np.inf)
        x, y = (np.floor(points[:,:2]/res).astype(int) - offset).T
        keep = (x>=0) & (x<shape[1]) & (y>=0) & (y<shape[0])
        np.maximum.at(z, (y[keep],x[keep]), points[keep,2])
        return z

    # Cover ground voxels straddling grid edges. Use the anchor only in holes.
    floor = maximum_filter(highest(ground), size=3, mode='constant', cval=-np.inf)
    floor[~np.isfinite(floor)] = snap['floor_z']
    # A current obstacle gets a visible cap in its own cell, never its neighbours.
    return np.maximum(floor, highest(hazards)) + half + .02


def _render_plan(pubs, header, voxel_size, snap):
    import rospy
    from geometry_msgs.msg import Point
    from std_msgs.msg import ColorRGBA
    from visualization_msgs.msg import Marker, MarkerArray

    def publish_sweep(header, snap):
        # Stable IDs and explicit deletes clear a previous turn on idle/timeout.
        def marker(name, kind):
            m=Marker(header=header,ns=name,type=kind,action=Marker.DELETE)
            m.pose.orientation.w=1.
            m.lifetime=rospy.Duration.from_sec(.6)
            return m
        area=marker('swept_body',Marker.CUBE_LIST)
        frames=marker('predicted_body',Marker.LINE_LIST)
        hit=marker('first_block',Marker.SPHERE)
        zone=marker('operator_start_zone',Marker.LINE_STRIP)
        if snap['valid'] and snap['start_zone_centre_xy'] is not None:
            cx,cy=snap['start_zone_centre_xy']
            radius=snap['start_zone_radius_m']
            z=snap['floor_z']+voxel_size*.5+.065
            zone.action=Marker.ADD
            zone.scale.x=.025
            zone.color=ColorRGBA(.10,.45,1.,1.)
            zone.points=[Point(cx+radius*np.cos(t),cy+radius*np.sin(t),z)
                         for t in np.linspace(0.,2*np.pi,97)]
        visual=snap['sweep_visual']
        if visual and visual['outlines']:
            z=snap['floor_z']+voxel_size*.5+.045
            area.action=frames.action=Marker.ADD
            area.scale.x=area.scale.y=snap['resolution']*.92
            area.scale.z=.012
            area.color=ColorRGBA(.2,.85,1.,.38)
            area.points=[Point(x,y,z) for x,y in visual['cells']]
            frames.scale.x=.014
            frames.color=ColorRGBA(1.,1.,1.,.85)
            outlines=visual['outlines']
            for i in np.linspace(0,len(outlines)-1,min(7,len(outlines)),dtype=int):
                corners=[Point(x,y,z+.04) for x,y in outlines[i]]
                for j in range(4):
                    frames.points.extend([corners[j-1],corners[j]])
            block=snap['sweep']['first_block']
            if block:
                hit.action=Marker.ADD
                hit.scale.x=hit.scale.y=hit.scale.z=.13
                hit.color=ColorRGBA(1.,.1,.05,1.)
                hit.pose.position=Point(*block['cell_xy'],z+.08)
        pubs['sweep'].publish(MarkerArray(markers=[area,frames,hit,zone]))

    if pubs['sweep'].get_num_connections():
        publish_sweep(header,snap)
    if not pubs['map'].get_num_connections():
        return
    marker=Marker(header=header,ns='obstacle_only_assumed_flat_area',type=Marker.CUBE_LIST)
    marker.pose.orientation.w=1.;marker.scale.x=marker.scale.y=snap['resolution']*.95;marker.scale.z=.015
    marker.lifetime=rospy.Duration.from_sec(1.)
    marker.color.a=1.;marker.action=Marker.ADD if snap['valid'] else Marker.DELETE
    if snap['valid']:
        heights = risk_heights(snap, voxel_size)
        y,x=np.nonzero((snap['grid']>=0) | snap['uncertain'])
        for cy,cx in zip(y,x):
            xy=snap['origin']+(np.array([cx,cy])+.5)*snap['resolution']
            risk = snap['grid'][cy,cx] >= 50 or snap['uncertain'][cy,cx]
            z = heights[cy,cx] if risk else snap['floor_z']+voxel_size*.5+.01
            marker.points.append(Point(xy[0],xy[1],float(z)))
            if snap['grid'][cy,cx]==100:
                color=ColorRGBA(1.,.05,.05,1.)
            elif snap['grid'][cy,cx]==50:
                color=ColorRGBA(1.,.55,.05,.55)
            elif snap['uncertain'][cy,cx]:
                color=ColorRGBA(.85,.25,1.,.85)
            elif snap['assumed_start'][cy,cx]:
                color=ColorRGBA(.25,.65,1.,.7)
            else:
                color=ColorRGBA(.20,.30,.42,.15)
            marker.colors.append(color)
    pubs['map'].publish(marker)
