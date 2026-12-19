"""Expensive RViz layers, isolated from DDS and the private motion link."""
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
