"""Local ground estimates from one odom voxel snapshot. No gap filling."""
import math

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components


def _gradient(count, xx, yy, xy, xz, yz):
    """Solve the two normal equations only for a well-spread footprint."""
    det = xx*yy - xy*xy
    usable = (count >= 6) & (det > .1*(xx+yy))
    denom = np.where(usable, det, 1.)
    return (yy*xz-xy*yz)/denom, (xx*yz-xy*xz)/denom, usable


def _fit(x, y, z, keep):
    """Centred least squares for a batch of small neighbourhoods, in cell units."""
    count = keep.sum(axis=1)
    n = np.maximum(count, 1)

    def mean(values):
        return np.where(keep, values, 0.).sum(axis=1) / n

    mx, my, mz = mean(x), mean(y), mean(z)
    xx, yy, xy = mean(x*x)-mx*mx, mean(y*y)-my*my, mean(x*y)-mx*my
    xz, yz = mean(x*z)-mx*mz, mean(y*z)-my*mz
    a, b, usable = _gradient(count, xx, yy, xy, xz, yz)
    return a, b, mz-a*mx-b*my, usable


def _planes(base, res, gradient, noise):
    """Predict the lowest return from neighbours, never from the query itself."""
    padded = np.pad(base, 2, constant_values=np.nan)
    v, u = np.mgrid[-2:3, -2:3].reshape(2,-1)
    reach = np.hypot(u,v)*res*gradient + noise
    height = np.full_like(base, np.nan)
    gx, gy = np.zeros_like(base), np.zeros_like(base)
    rows, cols = np.nonzero(np.isfinite(base))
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
    return height, gx, gy


def _components(base, height, jump, noise):
    """Only join observed side neighbours with compatible steps and trends."""
    index = np.arange(base.size).reshape(base.shape)
    edges = []
    for left, right in ((index[:,:-1], index[:,1:]), (index[:-1], index[1:])):
        dz = base.ravel()[right] - base.ravel()[left]
        trend = height.ravel()[right] - height.ravel()[left]
        join = (np.abs(dz) <= jump) & (np.abs(dz-trend) <= noise)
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
    base = np.where(usable, low, np.nan)
    gradient, noise, jump = _limits(settings, voxel_size)
    height, _, _ = _planes(base, res, gradient, noise)
    labels = _components(base, height, jump, min(jump, 1.5*noise))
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


def estimate(points, centre, anchor, settings, voxel_size):
    """Return per-return Z residuals, support flags and an observed re-anchor.

    Only supported cells may contribute ground. A nearby plane can classify
    a protrusion, but can never supply missing ground on its far side.
    """
    res = settings['grid_resolution_m']
    band = settings['ground_tolerance_m']
    gradient, noise, jump = _limits(settings, voxel_size)
    info = dict(model='local', state='insufficient_support', fit_cells=0,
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
    base = np.full((y.max()+1,x.max()+1),np.nan)
    # Outside returns can still be hazards, never a bridge around a gap.
    inside = np.linalg.norm(points[:,:2]-centre,axis=1) <= settings['preview_radius_m']
    np.fmin.at(base, (y[inside],x[inside]), points[inside,2])
    height, gx, gy = _planes(base, res, gradient, noise)
    rows, cols = np.nonzero(np.isfinite(height))
    info['fit_cells'] = len(rows)
    if not len(rows):
        return unknown()
    xy = (origin + np.column_stack((cols,rows)) + .5)*res
    dx, dy = (anchor[:2]-xy).T
    predicted = height[rows,cols] + gx[rows,cols]*dx + gy[rows,cols]*dy
    distance = np.hypot(dx,dy)
    candidates = (distance <= max(3*res,.4)) & (np.abs(predicted-anchor[2]) <= band)
    if not candidates.any():
        info['state'] = 'anchor_unconfirmed'
        return unknown()
    k = np.argmin(np.where(candidates, distance, np.inf))
    labels = _components(base, height, jump, min(jump, 1.5*noise))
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
    ny, nx = nearest[:,y,x]
    reference = (height[ny,nx] + res*(gx[ny,nx]*(x-nx) + gy[ny,nx]*(y-ny)))
    reference[distance[y,x] > 2] = np.nan
    supported = connected[y,x]
    # Keep a second return above a lower, supported one from lifting the floor.
    residual = points[:,2] - reference
    residual[supported] = np.maximum(residual[supported],
                                     points[supported,2]-base[y[supported],x[supported]])
    info.update(state='connected', min_z_m=float(height[connected].min()),
                max_z_m=float(height[connected].max()))
    k = np.argmin(np.where(usable,near,np.inf))
    next_anchor = np.r_[xy[k],height[rows[k],cols[k]]]
    return residual, supported, next_anchor, info
