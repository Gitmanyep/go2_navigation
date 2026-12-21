"""Registered obstacle observations. Only the planner thread mutates this layer."""
from collections import deque
import zlib
import numpy as np
from scipy.spatial import cKDTree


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
        self.unknown = {c:t for c,t in self.unknown.items() if stamp-t<=.30}
        out["deskewed_unreferenced_cells"]=len(self.unknown)
        # Require three distinct, paired successors as well as a newer
        # factory map. Missing inputs and repeated checks do not age a veto.
        if len(self.previous)>=3 and not stale:
            newest_three = self.previous[-3][0]
            self.hits = {c:t for c,t in self.hits.items()
                         if stamp-t<=.30 or min(engine.source_stamp,newest_three)<=t}
        self.support = {c:q for c,q in self.support.items()
                        if c in engine.hazard_stamps and stamp-q[-1]<=.35}
        # A transient veto lasts through a newer paired voxel observation.
        # Never age it out on an expired or missing input.
        combined = engine.voxel_obstacles | self.hits.keys()
        out['transient_scan_cells'] = len(self.hits.keys()-engine.hazard_stamps.keys()
                                          -engine.voxel_obstacles-engine.low_returns)
        if combined != engine.obstacles:
            engine.obstacles = combined
            engine._projection = None
        out.update(deskewed_obstacle_cells=len(self.hits),obstacle_cells=len(combined),
                   voxel_veto_cells=len(engine.voxel_obstacles-self.hits.keys()),
                   deskewed_only_cells=len(self.hits.keys()-engine.voxel_obstacles))
        return 'deskewed_backlog' if stale else None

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
        # Only other obstacle returns count as structure. A ground point
        # nearby (or a duplicate XYZ) cannot confirm an isolated spike.
        structured = set()
        if hazards - engine.hazard_stamps.keys() - engine.voxel_obstacles:
            xyz = np.unique(a[hit],axis=0)
            if len(xyz)>1:
                distance = cKDTree(xyz).query(xyz,k=2)[0][:,1]
                structured = set(map(tuple,np.floor(xyz[distance<=.20,:2]/res).astype(int).tolist()))
        for c in hazards:
            self.hits[c] = stamp
            self.support.pop(c,None)
            engine.review_progress.pop(c,None)
            # Current factory occupancy already vetoes the cell. Its last
            # timestamp is transferred once when that occupancy disappears.
            if c in engine.voxel_obstacles or c in engine.low_returns:
                continue
            if (c not in engine.hazard_stamps and c not in structured
                    and not repeated_hit(c,stamp,self.previous)):
                continue
            engine.hazard_stamps[c] = max(stamp,engine.hazard_stamps.get(c,0.))
            if engine.voxel_size_verified and c not in engine.mixed_columns:
                engine.reviewable.add(c)
        # Include empty frames: three hits ever is not three of five.
        self.previous.append((stamp,hazards))
        # Require multiple distinct positive ground observations in the
        # exact column. Never treat a missed beam as clearing evidence.
        conflict = keys(near & ~clean)
        for c in conflict:
            self.support.pop(c,None)
            engine.review_progress.pop(c,None)
        for c in (keys(clean)-conflict) & engine.hazard_stamps.keys():
            if stamp<=engine.hazard_stamps[c]:
                continue
            q = self.support.setdefault(c,deque(maxlen=8))
            if q and stamp-q[-1]>.35:
                q.clear()
            q.append(stamp)

    def confirms(self, cell, hazard_stamp):
        q = self.support.get(cell)
        return bool(q and len(q)>=3 and q[-3]>hazard_stamp and self.clock.last-q[-1]<=.35)
