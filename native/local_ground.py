"""Local ground estimates from one odom voxel snapshot. No gap filling."""
import math

import numpy as np
from scipy.ndimage import convolve, distance_transform_edt, maximum_filter
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components
from native.footprint_sweep import refinement_tiers

MIN_FIT_CELLS = 6
MIN_WIDE_INLIERS = 12


def _gradient(count, xx, yy, xy, xz, yz, geometry=None):
    """Solve the two normal equations only for a well-spread footprint."""
    det = xx*yy - xy*xy
    threshold = .1*(xx+yy)
    usable = (count >= MIN_FIT_CELLS) & (det > threshold)
    if geometry is not None:
        geometry.append((count, det, threshold))
    denom = np.where(usable, det, 1.)
    return (yy*xz-xy*yz)/denom, (xx*yz-xy*xz)/denom, usable


def _fit(x, y, z, keep, weights=None, geometry=None):
    """Centred least squares for a batch of small neighbourhoods, in cell units."""
    count = keep.sum(axis=1)
    n = np.maximum(count if weights is None else weights.sum(axis=1), 1e-12)

    # The 5x5 pass dominates fitting. Reuse the same mask and finite
    # heights for all moments instead of allocating nine masked matrices.
    if weights is None and geometry is None and x.shape==(25,):
        mask = keep.astype(float)
        heights = np.where(keep,z,0.)
        def moment(values,offset):
            return np.einsum('ij,j->i',values,offset)/n
        mx,my = moment(mask,x),moment(mask,y)
        mz = heights.sum(axis=1)/n
        xx,yy = moment(mask,x*x)-mx*mx,moment(mask,y*y)-my*my
        xy = moment(mask,x*y)-mx*my
        xz,yz = moment(heights,x)-mx*mz,moment(heights,y)-my*mz
        a,b,usable = _gradient(count,xx,yy,xy,xz,yz)
        return a,b,mz-a*mx-b*my,usable

    def mean(values):
        if weights is not None:
            # The IRLS caller replaces missing samples with finite zeros.
            return (weights*values).sum(axis=1)/n
        return np.where(keep, values, 0.).sum(axis=1) / n

    mx, my, mz = mean(x), mean(y), mean(z)
    xx, yy, xy = mean(x*x)-mx*mx, mean(y*y)-my*my, mean(x*y)-mx*my
    xz, yz = mean(x*z)-mx*mz, mean(y*z)-my*mz
    a, b, usable = _gradient(count, xx, yy, xy, xz, yz, geometry)
    return a, b, mz-a*mx-b*my, usable


def _planes(base, res, gradient, noise, trace=None, info=None):
    """Predict the lowest return from neighbours, never from the query itself."""
    padded = np.pad(base, 2, constant_values=np.nan)
    v, u = np.mgrid[-2:3, -2:3].reshape(2,-1)
    reach = np.hypot(u,v)*res*gradient + noise
    height = np.full_like(base, np.nan)
    gx, gy = np.zeros_like(base), np.zeros_like(base)
    # Cache only the deterministic 5x5 calculation. A changed or missing
    # sample invalidates every dependent plane, including across a roll.
    compute = np.isfinite(base)
    if trace is not None and 'origin' in trace:
        key = (tuple(trace['origin']),base.shape,res,gradient,noise)
        previous = trace.pop('previous_planes',None)
        if previous is not None and previous[0]==key:
            _,old,h,x,y = previous
            changed = (old!=base) & (np.isfinite(old) | compute)
            reuse = compute & ~maximum_filter(changed,size=5,mode='constant')
            height[reuse],gx[reuse],gy[reuse] = h[reuse],x[reuse],y[reuse]
            compute &= ~reuse
            if info is not None:
                info['planes_reused'] = int(reuse.sum())
    rows, cols = np.nonzero(compute)
    for offset in range(0, len(rows), 4096):
        sl = slice(offset, offset+4096)
        ij = rows[sl], cols[sl]
        z = padded[rows[sl,None]+2+v,cols[sl,None]+2+u] - base[ij][:,None]
        keep = (np.abs(z) <= reach) & ((u != 0) | (v != 0))
        a, b, c, ok = _fit(u,v,z,keep)
        keep &= np.abs(z - (a[:,None]*u + b[:,None]*v + c[:,None])) <= noise
        a, b, c, enough = _fit(u,v,z,keep)
        valid = ok & enough & (np.hypot(a,b) <= gradient*res) & (np.abs(c) <= noise)
        height[ij] = np.where(valid, base[ij]+c, np.nan)
        gx[ij], gy[ij] = a/res, b/res
    if trace is not None and 'origin' in trace:
        # The wide pass modifies its working arrays. Never share them
        # with the next worker or cache any classification/lease.
        trace['planes'] = (key,base,height.copy(),gx.copy(),gy.copy())
    return height, gx, gy


def _lower_median(low, x, y, z, thickness):
    """Median of the bottom layer only. Keep the raw minimum separately."""
    keep = z <= low[y,x] + thickness + 1e-6
    keys = y[keep]*low.shape[1] + x[keep]
    if not len(keys):
        return low.copy()
    values = z[keep]
    # Quantized columns normally have at most two distinct bottom heights.
    # Prove this exactly before replacing the sort with two counts.
    upper = values != low.ravel()[keys]
    uk = keys[upper]
    high = low.copy()
    high.ravel()[uk] = values[upper]
    if np.all(high.ravel()[uk] == values[upper]):
        balance = 2*np.bincount(uk,minlength=low.size)-np.bincount(keys,minlength=low.size)
        balance = balance.reshape(low.shape)
        return np.where(balance<0,low,np.where(balance>0,high,.5*(low+high)))
    order = np.lexsort((values, keys))
    keys, values = keys[order], values[order]
    starts = np.r_[0, np.flatnonzero(np.diff(keys))+1]
    ends = np.r_[starts[1:], len(keys)]
    mid = starts+ends
    base = low.copy()
    base.flat[keys[starts]] = .5*(values[(mid-1)//2]+values[mid//2])
    return base


def _huber_weights(residual, delta):
    return delta / np.maximum(delta, np.abs(residual))


def _wide_fit(base, rows, cols, res, gradient, delta, audit=None, voxel_size=0.):
    """9x9 Huber IRLS, excluding the query. Require independent local support."""
    v, u = np.mgrid[-4:5, -4:5].reshape(2,-1)
    padded = np.pad(base, 4, constant_values=np.nan)
    z = padded[rows[:,None]+4+v, cols[:,None]+4+u] - base[rows,cols,None]
    reach = np.hypot(u,v)*res*gradient + 2*delta
    keep = (np.abs(z) <= reach) & ((u != 0) | (v != 0))
    z = np.where(keep,z,0.)
    geometry = [] if audit is not None else None
    a, b, c, ok = _fit(u,v,z,keep,geometry=geometry)
    for _ in range(2):
        error = z - (a[:,None]*u+b[:,None]*v+c[:,None])
        a, b, c, enough = _fit(u,v,z,keep,weights=keep*_huber_weights(error,delta),
                               geometry=geometry)
        ok &= enough
    error = z - (a[:,None]*u+b[:,None]*v+c[:,None])
    residual_limit = delta+1e-6
    inliers = keep & (np.abs(error) <= residual_limit)
    core = inliers & (np.abs(u)<=2) & (np.abs(v)<=2)
    # Large windows cannot replace absent or collinear 5x5 observations.
    _, _, _, spread = _fit(u,v,z,core,geometry=geometry)
    count = inliers.sum(axis=1)
    eligible = keep.sum(axis=1)
    slope = np.hypot(a,b)
    centre_error = np.abs(c)
    enough_inliers = count >= MIN_WIDE_INLIERS
    enough_fraction = 3*count >= 2*eligible
    slope_ok = slope <= gradient*res
    centre_ok = centre_error <= residual_limit
    # Cross-check marginal wide estimates against two independent local
    # interpolations. Neither pair may bridge a missing return or a step.
    pairs = z[:,[39,41,31,49]].reshape(-1,2,2)
    local = pairs.mean(axis=2)
    allowance = .25*min(delta,voxel_size)
    recovered = (~centre_ok & (centre_error <= residual_limit+allowance)
                 & (count>=72) & (core.sum(axis=1)==24)
                 & (np.abs(local)<=residual_limit).all(axis=1)
                 & (np.abs(local-c[:,None])<=2*allowance).all(axis=1)
                 & (np.abs(pairs)<=residual_limit+allowance).all(axis=(1,2)))
    centre_ok |= recovered
    valid = ok & spread & enough_inliers & enough_fraction & slope_ok & centre_ok
    if audit is not None:
        # Reuse the actual comparisons, including the exact integer ratio.
        # Keep one short vector per metric, never the 9x9 sample arrays.
        core_count = geometry[-1][0]
        audit.update(recovered=recovered, rows=rows, cols=cols, geometry=geometry, eligible=eligible,
                     inliers=count, slope=slope, res=res, gradient=gradient,
                     centre_error=centre_error, residual_limit=residual_limit,
                     failures=dict(
                         wide_neighbours=eligible < MIN_FIT_CELLS,
                         wide_spread=~ok & (eligible >= MIN_FIT_CELLS),
                         core_inliers=core_count < MIN_FIT_CELLS,
                         core_spread=~spread & (core_count >= MIN_FIT_CELLS),
                         inlier_count=~enough_inliers, inlier_ratio=~enough_fraction,
                         slope=~slope_ok, centre_residual=~centre_ok))
    return base[rows,cols]+c, a/res, b/res, valid


def _surface(base, xy, centre, settings, voxel_size, info, focus=None, trace=None):
    """Bounded second pass, prioritizing nearby uncertain cells."""
    res = settings['grid_resolution_m']
    gradient, noise, jump = _limits(settings, voxel_size)
    height, gx, gy = _planes(base, res, gradient, noise, trace, info)
    if not settings.get('ground_multiscale', False):
        return height, gx, gy, None
    delta = min(settings['ground_huber_delta_m'], settings['ground_tolerance_m'])
    observed = np.isfinite(base)
    local = np.isfinite(height)
    suspect = ~local | (np.abs(base-height) > .75*noise)
    for axis in (0,1):
        # A consistent slope needs no second pass, even on a long uphill.
        change = ((np.abs(np.diff(base,axis=axis)) > jump)
                  | (np.abs(np.diff(base-height,axis=axis)) > noise))
        sides = np.moveaxis(suspect,axis,0)
        sides[:-1] |= np.moveaxis(change,axis,0)
        sides[1:] |= np.moveaxis(change,axis,0)
    # Do not spend the refinement budget on gaps or isolated returns.
    support = convolve(observed.astype(np.int16), np.ones((5,5),np.int16), mode='constant')
    suspect &= observed & (support >= 7)
    wide = np.zeros_like(observed)
    rows, cols = np.nonzero(suspect)
    limit = settings['ground_refine_max_cells']
    if trace is not None:
        trace.pop('wide_audit', None)
        info['refine_rejections'] = {}
        codes = np.zeros_like(base, dtype=np.uint8)
        codes[observed] = 1
        codes[suspect] = 2
        trace['codes'] = codes
    info.update(small_fit_cells=int(local.sum()), refine_candidates=len(rows), huber_delta_m=delta,
                refined_cells=min(len(rows),limit), refine_skipped=max(0,len(rows)-limit),
                wide_fit_cells=0, recovered_cells=0)
    if focus is not None:
        info.update(body_candidates=0,body_refined=0,sweep_candidates=0,sweep_refined=0)
    if not len(rows):
        return height, gx, gy, wide
    if focus is not None:
        position, yaw, hazard_size = focus
        dx, dy = (xy[rows,cols]-position).T
        tier = refinement_tiers(settings,dx,dy,yaw,hazard_size)
        priority = np.lexsort((dx*dx+dy*dy, tier))[:limit]
        info.update(body_candidates=int((tier==0).sum()),body_refined=int((tier[priority]==0).sum()),
                    sweep_candidates=int((tier==1).sum()),sweep_refined=int((tier[priority]==1).sum()))
        rows, cols = rows[priority], cols[priority]
    elif len(rows) > limit:
        priority = np.argsort(np.linalg.norm(xy[rows,cols]-centre,axis=1), kind='stable')[:limit]
        rows, cols = rows[priority], cols[priority]
    audit = {} if trace is not None else None
    h, dx, dy, ok = _wide_fit(base,rows,cols,res,gradient,delta,audit,voxel_size)
    known = local[rows,cols]
    gap = np.abs(h-height[rows,cols])
    consistent = ~known | (gap <= noise)
    ok &= consistent
    if audit is not None:
        audit.update(gap=gap, gap_limit=noise)
        audit['failures']['scale_conflict'] = ~consistent
        trace['wide_audit'] = audit
        recovered = ok & audit['recovered']
        info['centre_recovered'] = int(recovered.sum())
        trace['recovered_indices'] = rows[recovered], cols[recovered]
        info['refine_rejections'] = {key: int(np.count_nonzero(mask))
                                     for key,mask in audit['failures'].items()}
    # Unchecked or conflicting candidate cells remain unknown.
    height[suspect] = np.nan
    selected = rows[ok], cols[ok]
    height[selected], gx[selected], gy[selected] = h[ok], dx[ok], dy[ok]
    wide[selected] = True
    if trace is not None:
        codes[rows,cols] = 3
        codes[selected] = 4
    info.update(wide_fit_cells=int(ok.sum()), recovered_cells=int((ok & ~known).sum()))
    return height, gx, gy, wide


def _isolated_join(dz, trend, jump, both_fitted, ledge):
    """Allow opposing 5 cm deviations only with corroborated local trends."""
    return (both_fitted & np.logical_not(ledge) & (np.abs(dz) > jump)
            & (np.abs(dz) <= .10+1e-6) & (np.abs(trend) <= jump)
            & (np.abs(dz-trend) <= .10+1e-6))


def _components(base, height, jump, noise, wide=None):
    """Only join observed side neighbours with compatible steps and trends."""
    index = np.arange(base.size).reshape(base.shape)
    edges = []
    for left, right in ((index[:,:-1], index[:,1:]), (index.T[:,:-1], index.T[:,1:])):
        dz = base.ravel()[right] - base.ravel()[left]
        trend = height.ravel()[right] - height.ravel()[left]
        join = (np.abs(dz) <= jump) & (np.abs(dz-trend) <= noise)
        if wide is not None:
            # An isolated quantization jump can be explained by agreement
            # across both windows. Parallel, same-sign steps remain barriers.
            sharp = np.abs(dz) > jump
            edge = np.where(sharp,np.sign(dz),0)
            pair = (edge[1:] != 0) & (edge[1:] == edge[:-1])
            ledge = np.zeros_like(sharp)
            ledge[1:] |= pair
            ledge[:-1] |= pair
            join |= _isolated_join(dz, trend, jump, wide.ravel()[left] & wide.ravel()[right], ledge)
        edges.append((left[join], right[join]))
    i, j = (np.concatenate(side) for side in zip(*edges))
    graph = csr_matrix((np.ones(len(i), bool), (i,j)), shape=(base.size,base.size))
    _, labels = connected_components(graph, directed=False)
    return labels.reshape(base.shape)


def _limits(settings, voxel_size):
    res = settings['grid_resolution_m']
    band = settings['ground_tolerance_m']
    gradient = math.tan(math.radians(settings['ground_fit_max_slope_deg']))
    noise = min(band, .5*voxel_size + .25*res*gradient)
    jump = min(band, max(voxel_size, res*gradient)) + 1e-6
    return gradient, noise, jump


def nearby_floor(points, position, settings, voxel_size, previous_xy=None):
    """Choose an observed patch outside the body, only during initialization."""
    res = settings['grid_resolution_m']
    centre = position[:2]
    body = max(settings['robot_radius_m'], .5*math.hypot(
        settings.get('robot_length_m', .67), settings.get('robot_width_m', .36)))
    reach = min(1.5, settings['preview_radius_m'])
    near = points[np.linalg.norm(points[:,:2]-centre, axis=1) <= reach]
    if not len(near):
        return None
    cells = np.floor(near[:,:2]/res).astype(int)
    origin = cells.min(axis=0)
    x, y = (cells-origin).T
    low = np.full((y.max()+1, x.max()+1), np.inf)
    high = np.full_like(low, -np.inf)
    np.minimum.at(low, (y,x), near[:,2])
    np.maximum.at(high, (y,x), near[:,2])
    yy, xx = np.indices(low.shape)
    xy = (origin + np.stack((xx,yy), axis=-1) + .5)*res
    r = np.linalg.norm(xy-centre, axis=-1)
    # Reject entire vertical columns before fitting. Never crop the cloud
    # used later for obstacle detection or count an unobserved cell as support.
    usable = (np.isfinite(low) & (r >= body + res*math.sqrt(.5)) & (high-low <= .10+1e-6)
              & (low >= position[2]-.60) & (high <= position[2]-.10))
    if settings.get('ground_multiscale', False):
        low = _lower_median(low, x, y, near[:,2], min(voxel_size, .05))
    base = np.where(usable, low, np.nan)
    _, noise, jump = _limits(settings, voxel_size)
    height, _, _, wide = _surface(base, xy, centre, settings, voxel_size, {})
    labels = _components(base, height, jump, min(jump, 1.5*noise), wide)
    fitted = np.isfinite(height)
    counts = np.bincount(labels.ravel())
    candidates = fitted & (r <= .8) & (counts[labels] >= 7)
    if not candidates.any():
        return None
    # Prefer the same patch over a different equally near side of the dog.
    distance = r if previous_xy is None else np.linalg.norm(xy-previous_xy, axis=-1)
    indices = np.flatnonzero(candidates)
    for index in indices[np.argsort(distance.ravel()[indices])]:
        i, j = np.unravel_index(index, r.shape)
        patch = (labels == labels[i,j]) & (np.linalg.norm(xy-xy[i,j], axis=-1) <= .30+1e-6)
        if patch.sum() < 7:
            continue
        z = float(np.median(base[patch]))
        if abs(z-height[i,j]) <= noise:
            return np.r_[xy[i,j], z]
    return None


def refinement_status(trace, cell):
    """Look up the actual blocked world cell without logging a whole map."""
    if 'codes' not in trace:
        return 'unavailable'
    x,y = cell-trace['origin']
    codes = trace['codes']
    if not (0 <= y < codes.shape[0] and 0 <= x < codes.shape[1]):
        return 'no_return'
    return ('no_return','not_candidate','budget_skipped','rejected','accepted')[codes[y,x]]


def refinement_rejection(trace, cell):
    """Serialize only a rejected blocking cell from this cloud's fit batch."""
    audit = trace.get('wide_audit')
    if audit is None or refinement_status(trace,cell) != 'rejected':
        return None
    x,y = cell-trace['origin']
    matches = np.flatnonzero((audit['rows']==y) & (audit['cols']==x))
    if len(matches) != 1:
        return None
    return _rejection_metrics(audit,matches[0])


def _rejection_metrics(audit, i):
    reasons = [name for name,failed in audit['failures'].items() if failed[i]]
    eligible = int(audit['eligible'][i])
    count = int(audit['inliers'][i])
    gap = float(audit['gap'][i])
    # Invalid plane geometry can produce placeholder coefficients. Report
    # computed checks, but flag the slope and residual as unreliable.
    geometry_failures = {}
    stages = ('initial','huber_1','huber_2','core_5x5')
    for stage,(n,det,threshold) in zip(stages,audit['geometry']):
        if n[i] < MIN_FIT_CELLS or det[i] <= threshold[i]:
            geometry_failures[stage] = dict(cells=int(n[i]), determinant=float(det[i]),
                                             must_exceed=float(threshold[i]))
    return dict(reasons=reasons, geometry_failures=geometry_failures,
                plane_valid=not any(stage in geometry_failures for stage in stages[:3]),
                eligible_neighbours=eligible, min_fit_cells=MIN_FIT_CELLS,
                core_inliers=int(audit['geometry'][-1][0][i]),
                inlier_count=count, min_inliers=MIN_WIDE_INLIERS,
                inlier_ratio=count/eligible if eligible else None, min_inlier_ratio=2/3,
                slope_deg=math.degrees(math.atan(audit['slope'][i]/audit['res'])),
                max_slope_deg=round(math.degrees(math.atan(audit['gradient'])),12),
                centre_residual_m=float(audit['centre_error'][i]),
                residual_limit_m=float(audit['residual_limit']),
                scale_gap_m=gap if math.isfinite(gap) else None,
                scale_gap_limit_m=float(audit['gap_limit']))


def _ground_coverage(points, x, y, shape, res, reliable):
    """Bits 0..3 mark measured quadrants. Bit 4 vetoes a mixed column."""
    half = np.floor((points[:,:2]/res)*2).astype(np.int64) & 1
    bits = 1 << (half[:,0]+2*half[:,1])
    coverage = np.zeros(shape, np.uint8)
    np.bitwise_or.at(coverage, (y,x), np.where(reliable,bits,16).astype(np.uint8))
    return coverage


def estimate(points, centre, anchor, settings, voxel_size, *, focus=None, trace=None):
    """Return per-return Z residuals, support flags and an observed re-anchor.

    Only supported cells may contribute ground. A nearby plane can classify
    a protrusion, but can never supply missing ground on its far side.
    """
    res = settings['grid_resolution_m']
    band = settings['ground_tolerance_m']
    _, noise, jump = _limits(settings, voxel_size)
    info = dict(model='local', state='insufficient_support', fit_cells=0,
                multiscale=settings.get('ground_multiscale',False),
                anchor_xyz=anchor.tolist() if anchor is not None else None,
                fit_residual_limit_m=noise)

    def unknown():
        return np.full(len(points),np.nan), np.zeros(len(points),bool), None, info

    if anchor is None:
        info['state'] = 'reselect_ground'
        return unknown()
    if not len(points):
        return unknown()
    # The caller has cropped the raw input to the bounded preview area.
    cells = np.floor(points[:,:2]/res).astype(int)
    origin = cells.min(axis=0)
    x, y = (cells-origin).T
    low = np.full((y.max()+1,x.max()+1),np.nan)
    # Outside returns can still be hazards, never a bridge around a gap.
    inside = np.linalg.norm(points[:,:2]-centre,axis=1) <= settings['preview_radius_m']
    np.fmin.at(low, (y[inside],x[inside]), points[inside,2])
    base = low
    if info['multiscale']:
        base = _lower_median(low, x[inside], y[inside], points[inside,2], min(voxel_size, .05))
    yy, xx = np.indices(base.shape)
    grid_xy = (origin + np.stack((xx,yy),axis=-1) + .5)*res
    if trace is not None:
        trace['origin'] = origin
    height, gx, gy, wide = _surface(base, grid_xy, centre, settings, voxel_size, info, focus, trace)
    rows, cols = np.nonzero(np.isfinite(height))
    info['fit_cells'] = len(rows)
    if not len(rows):
        return unknown()
    xy = grid_xy[rows,cols]
    dx, dy = (anchor[:2]-xy).T
    predicted = height[rows,cols] + gx[rows,cols]*dx + gy[rows,cols]*dy
    distance = np.hypot(dx,dy)
    candidates = (distance <= max(3*res,.4)) & (np.abs(predicted-anchor[2]) <= band)
    if not candidates.any():
        info['state'] = 'anchor_unconfirmed'
        return unknown()
    k = np.argmin(np.where(candidates, distance, np.inf))
    labels = _components(base, height, jump, min(jump, 1.5*noise), wide)
    connected = labels == labels[rows[k],cols[k]]
    if connected.sum() < 7:
        return unknown()
    near = np.linalg.norm(xy-centre,axis=1)
    usable = connected[rows,cols] & (near <= .8)
    if not usable.any():
        info['state'] = 'no_nearfield_support'
        return unknown()

    # Project only short distances for *hazard* detection near a wall/step.
    distance, nearest = distance_transform_edt(~connected, return_indices=True)
    if trace is not None and settings.get('topics',{}).get('deskewed'):
        ry,rx = nearest
        surface = height[ry,rx] + res*(gx[ry,rx]*(xx-rx)+gy[ry,rx]*(yy-ry))
        surface[distance>2] = np.nan
        trace['scan_reference'] = surface,low,connected
    ny, nx = nearest[:,y,x]
    reference = (height[ny,nx] + res*(gx[ny,nx]*(x-nx) + gy[ny,nx]*(y-ny)))
    reference[distance[y,x] > 2] = np.nan
    supported = connected[y,x]
    # Keep a second return above a lower, supported one from lifting the floor.
    residual = points[:,2] - reference
    if trace is not None and settings.get('history_ground_review') and settings.get('use_latest_voxel_snapshot'):
        # Never use the broad ground tolerance or extrapolation to clear risk.
        strict = min(.05, noise, band)
        reliable = (supported & inside & (np.abs(residual) <= strict)
                    & (points[:,2]-low[y,x] <= strict))
        coverage = _ground_coverage(points,x,y,base.shape,res,reliable)
        # A borderline estimate may guide navigation, never clear history.
        if 'recovered_indices' in trace:
            coverage[trace['recovered_indices']] |= 16
        trace['coverage'] = coverage
    residual[supported] = np.maximum(residual[supported],
                                     points[supported,2]-low[y[supported],x[supported]])
    info.update(state='connected', min_z_m=float(height[connected].min()),
                max_z_m=float(height[connected].max()))
    k = np.argmin(np.where(usable,near,np.inf))
    next_anchor = np.r_[xy[k],height[rows[k],cols[k]]]
    return residual, supported, next_anchor, info
