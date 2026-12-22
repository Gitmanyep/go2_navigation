"""Registered obstacle observations. Only the planner thread mutates this layer."""
import zlib
import numpy as np


def height_masks(dz, settings, voxel_size):
    """Both sources use the same local residual and vertical voxel interval."""
    half = voxel_size*.5
    above = dz-half > settings['robot_envelope_height_m']
    obstacle = (dz+half >= settings['floor_exclusion_m']) & ~above
    ground = (np.abs(dz) <= settings['ground_tolerance_m']) & ~obstacle
    low = (dz > settings['ground_tolerance_m']) & ~obstacle & ~above
    return obstacle, ground, low, above


class Deskewed:
    def __init__(self, settings, clock):
        self.s = settings
        self.clock = clock
        self.reset()

    def reset(self):
        self.clock.invalidate()
        self.latest = None
        self.hits = set()
        self.classified_pair = None
        self.last_crc = None
        self.error = 'waiting_for_deskewed'

    def observe(self, stamp, frame, points, mono):
        if frame != self.s['fixed_frame']:
            raise ValueError('deskewed_frame_mismatch')
        a = np.asarray(points, float)
        if (a.ndim!=2 or a.shape[1]!=3 or not 0<len(a)<=100000
                or not np.isfinite(a).all() or np.any(np.abs(a)>1e5)):
            raise ValueError('invalid_deskewed_cloud')
        a = a[np.any(a!=0,axis=1)]
        if not len(a):
            raise ValueError('empty_deskewed_cloud')
        self.clock.observe(stamp,frame,mono)
        crc = zlib.crc32(np.ascontiguousarray(a))
        if crc==self.last_crc:
            raise ValueError('deskewed_repeated_content')
        self.last_crc = crc
        self.latest = (stamp,mono,a)
        self.error = None

    def reject(self, reason):
        # Invalid data cannot remove a current obstruction.
        self.clock.invalidate()
        self.latest = self.classified_pair = None
        self.hits.clear()
        self.error = str(reason)

    def fuse(self, engine, now, out):
        stamp = self.clock.last
        if not self.clock.valid(now):
            return self.error or 'deskewed_timeout'
        skew = self.s['max_pair_skew_s']
        out.update(deskewed_stamp=stamp,deskewed_skew_ms=round((stamp-engine.source_stamp)*1000,2))
        if abs(stamp-engine.source_stamp)>skew or abs(stamp-engine.pose['stamp'])>skew:
            return 'deskewed_time_mismatch'
        trace = engine.fit_trace
        if 'scan_reference' not in trace:
            return 'deskewed_ground_unavailable'
        if self.latest is None or self.latest[0] != stamp or self.latest[1] <= engine.reset_mono:
            return 'waiting_for_deskewed'
        # Re-evaluate the same scan if the local surface changed. There is
        # no union over time, hold timer, or per-cell clearance latch.
        pair = (stamp,engine.source_stamp)
        if self.classified_pair != pair:
            self.hits,self.unreferenced = self._classify(self.latest[2],engine)
            self.classified_pair = pair
            engine._projection = None
        solid = engine.voxel_obstacles - engine.ground
        # A scan can confirm a mixed voxel column, never create a red cell alone.
        shared = self.hits & engine.voxel_obstacles
        engine.obstacles = solid | shared
        out.update(deskewed_unreferenced_cells=self.unreferenced,
                   deskewed_obstacle_cells=len(self.hits),obstacle_cells=len(engine.obstacles),
                   shared_obstacle_cells=len(shared),
                   deskewed_only_cells=len(self.hits-engine.voxel_obstacles))
        return None

    def _classify(self, a, engine):
        res = self.s['grid_resolution_m']
        trace = engine.fit_trace
        ref,low,connected = trace['scan_reference']
        cells = np.floor(a[:,:2]/res).astype(int)
        x,y = (cells-trace['origin']).T
        inside = (x>=0)&(y>=0)&(x<ref.shape[1])&(y<ref.shape[0])
        reach = self.s['preview_radius_m']+self.s['robot_radius_m']+engine.voxel_size
        near = np.sum((a[:,:2]-engine.area_centre)**2,axis=1)<=reach**2
        dz = np.full(len(a),np.nan)
        dz[inside] = a[inside,2]-ref[y[inside],x[inside]]
        supported = np.zeros(len(a),bool)
        supported[inside] = connected[y[inside],x[inside]]
        above_low = a[supported,2]-low[y[supported],x[supported]]
        dz[supported] = np.maximum(dz[supported],above_low)
        hit,_,_,_ = height_masks(dz,self.s,engine.current_voxel_size)
        # A return without a ground reference cannot vote for obstacle OR free.
        # Count it for diagnosis only. Support comes exclusively from voxels.
        unknown = set(map(tuple,cells[near & ~np.isfinite(dz)].tolist()))
        return set(map(tuple,cells[near & hit].tolist())), len(unknown)
