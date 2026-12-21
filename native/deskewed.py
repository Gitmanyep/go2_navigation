"""Registered obstacle observations. Only the planner thread mutates this layer."""
from collections import deque
import zlib
import numpy as np
from scipy.spatial import cKDTree


# Source seconds. Evidence also requires live scan, voxel and odometry leases.
TRANSIENT_S = .30
CONFIRMED_S = 1.
SUPPORT_WINDOW_S = 3.


def retain_hit(age, confirmed, advanced):
    return not advanced or age <= (CONFIRMED_S if confirmed else TRANSIENT_S)


def repeated_hit(cell, stamp, previous):
    """Current plus two other accepted frames in a five-frame window."""
    return sum(0 < stamp-t <= .35 and cell in hits for t,hits in previous) >= 2


class Deskewed:
    def __init__(self, settings, clock):
        self.s = settings
        self.clock = clock
        self.reset()

    def reset(self):
        self.clock.invalidate()
        self.queue = deque(maxlen=6)
        self.unknown = {}
        self.hits = {}
        self.previous = deque(maxlen=4)
        self.confirmed = set()
        self.unverified = set()
        self.ground_valid = None
        self.origin = None
        self.support = {}
        self.last_crc = None
        self.error = 'waiting_for_deskewed'

    def break_sequence(self):
        self.previous.clear()
        self.support.clear()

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
        if not self.clock.valid(mono):
            self.break_sequence()
        self.clock.observe(stamp,frame,mono)
        crc = zlib.crc32(np.ascontiguousarray(a))
        if crc==self.last_crc:
            raise ValueError('deskewed_repeated_content')
        self.last_crc = crc
        if len(self.queue)==self.queue.maxlen:
            self.break_sequence()
        self.queue.append((stamp,mono,a))
        self.error = None

    def reject(self, reason):
        # Invalid data cannot remove a current obstruction.
        self.clock.invalidate()
        self.queue.clear()
        self.break_sequence()
        self.error = str(reason)

    def fuse(self, engine, now, out):
        stamp = self.clock.last
        if not self.clock.valid(now):
            self.break_sequence()
            return self.error or 'deskewed_timeout'
        skew = self.s['max_pair_skew_s']
        out.update(deskewed_stamp=stamp,deskewed_skew_ms=round((stamp-engine.source_stamp)*1000,2))
        if abs(stamp-engine.source_stamp)>skew or abs(stamp-engine.pose['stamp'])>skew:
            self.break_sequence()
            return 'deskewed_time_mismatch'
        trace = engine.fit_trace
        if 'scan_reference' not in trace:
            return 'deskewed_ground_unavailable'
        # Discard pre-reset and unpaired observations together. Never
        # drain stale work one frame per cycle or count it as clean ground.
        stale = False
        while self.queue:
            t,received,a = self.queue.popleft()
            if (received<=engine.reset_mono or now-received>self.clock.timeout
                    or abs(t-engine.source_stamp)>skew or abs(t-engine.pose['stamp'])>skew):
                stale = True
                self.break_sequence()
                continue
            self._classify(a,t,engine)
        if stale:
            return 'deskewed_backlog'
        self.unknown = {c:t for c,t in self.unknown.items() if stamp-t<=TRANSIENT_S}
        # Invalid inputs and repeated planner ticks do not age a hit.
        if len(self.previous)>=3:
            advanced = min(engine.source_stamp,self.previous[-3][0])
            self.hits = {c:t for c,t in self.hits.items()
                         if retain_hit(stamp-t,c in self.confirmed,advanced>t)}
            self.confirmed.intersection_update(self.hits)
        # Only scans own dynamic occupancy. A mixed factory column cannot
        # certify support, even when the beam also saw the floor underneath.
        current = set(self.hits)
        self.support = {c:q for c,q in self.support.items() if stamp-q[-1]<=SUPPORT_WINDOW_S}
        # Project invalid ground as unknown, without inflating or labelling it
        # as an obstacle. The validity mask has exactly the map's extent.
        unsupported = set()
        if self.ground_valid is not None:
            y,x = np.nonzero(~self.ground_valid)
            unsupported = set(zip((x+self.origin[0]).tolist(),(y+self.origin[1]).tolist()))
        structural = engine.voxel_obstacles | engine.low_returns
        self.unverified = (structural | self.unknown.keys() | unsupported) - current
        engine.obstacles = current
        engine._projection = None
        out.update(deskewed_unreferenced_cells=len(self.unknown),
                   transient_scan_cells=len(current-self.confirmed),
                   confirmed_scan_cells=len(self.confirmed),
                   deskewed_obstacle_cells=len(current),obstacle_cells=len(current),
                   structure_unknown_cells=len(structural-current),
                   awaiting_ground_cells=len(unsupported-current-structural),
                   scan_unknown_cells=len(self.unverified),
                   deskewed_only_cells=len(current-engine.voxel_obstacles))
        return None

    def unknown_reason(self, engine, cell):
        if cell in engine.voxel_obstacles or cell in engine.low_returns:
            return 'mixed_voxel_structure'
        if cell in self.unknown:
            return 'no_local_ground_reference'
        return 'awaiting_ground_observation'

    def _align(self, origin, shape):
        # This is a validity mask for the current factory ground, not a
        # source of ground. Newly mapped columns still need connected voxels.
        origin = np.asarray(origin,int)
        if self.ground_valid is not None and self.ground_valid.shape==shape and np.array_equal(origin,self.origin):
            return
        valid = np.ones(shape,bool)
        if self.ground_valid is not None:
            dx,dy = origin-self.origin
            h,w = shape
            H,W = self.ground_valid.shape
            l,r = max(0,-dx),min(w,W-dx)
            t,b = max(0,-dy),min(h,H-dy)
            if l<r and t<b:
                valid[t:b,l:r] = self.ground_valid[t+dy:b+dy,l+dx:r+dx]
        self.ground_valid = valid
        self.origin = origin
        self.support = {c:q for c,q in self.support.items()
                        if 0<=c[0]-origin[0]<shape[1] and 0<=c[1]-origin[1]<shape[0]}

    def _observe_ground(self, cell, stamp):
        # One vote per distinct paired scan, irrespective of point density.
        q = self.support.setdefault(cell,deque(maxlen=3))
        if q and stamp<=q[-1]:
            return False
        q.append(stamp)
        return len(q)==3 and stamp-q[0]<=SUPPORT_WINDOW_S

    def _classify(self, a, stamp, engine):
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
        band = min(.05,engine.ground_fit['fit_residual_limit_m'])
        clean = supported & (abs(dz)<=band)
        clean[supported] &= abs(above_low)<=band
        dz[supported] = np.maximum(dz[supported],above_low)
        # Unreferenced returns cannot prove free space. Retain them as
        # blockers even inside the manually declared departure circle.
        hit = near & (dz>=self.s['floor_exclusion_m']) & (dz<=self.s['robot_envelope_height_m'])
        def keys(mask):
            return set(map(tuple,cells[mask].tolist()))
        self.unknown.update(dict.fromkeys(keys(near & ~np.isfinite(dz)),stamp))
        hazards = keys(hit)
        # Actual ground observations, never elapsed time, establish visibility.
        # A hit invalidates older support, also when both occur in one frame.
        self._align(trace['origin'],ref.shape)
        if hazards:
            xyz = np.unique(a[hit],axis=0)
            if len(xyz)>1:
                distance = cKDTree(xyz).query(xyz,k=2)[0][:,1]
                self.confirmed.update(map(tuple,np.floor(xyz[distance<=.20,:2]/res).astype(int).tolist()))
            for c in hazards:
                self.hits[c] = stamp
                if repeated_hit(c,stamp,self.previous):
                    self.confirmed.add(c)
        # Only confirmed hits invalidate previously measured support.
        # A missed scan cannot turn occlusion into free ground. A conflicting
        # return in the same column overrides floor returns in this frame.
        ox,oy = self.origin
        for cx,cy in hazards & self.confirmed:
            self.ground_valid[cy-oy,cx-ox] = False
        pending = np.zeros(len(a),bool)
        pending[inside] = ~self.ground_valid[y[inside],x[inside]]
        conflict = keys(pending & ~clean)
        for c in conflict:
            self.support.pop(c,None)
        for c in keys(pending & clean)-conflict:
            if self._observe_ground(c,stamp):
                self.ground_valid[c[1]-oy,c[0]-ox] = True
                del self.support[c]
        self.previous.append((stamp,hazards))
