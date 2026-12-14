"""Read-only local path preview on one calibrated physical map snapshot."""
import heapq
import math
import time

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial.transform import Rotation


def keypad_direction(snap, sample, now, mono):
    """Interpret a continuously held preview input in the current map body frame."""
    if not sample or not snap['valid'] or not snap.get('body_pose'):
        return None
    vector, stamp, expiry, mono_expiry = sample
    if not stamp <= now < expiry or mono >= mono_expiry:
        return None
    horizontal = Rotation.from_quat(snap['body_pose']['quaternion']).apply(vector)[:2]
    norm = np.linalg.norm(horizontal)
    if norm < .1:
        return None
    return horizontal/norm, stamp, expiry


def plan(snap, direction, cfg, now):
    empty = dict(path=[], candidate=[0., 0.])
    if not snap['valid']:
        return dict(empty,reason='map_unavailable')
    if not direction or not direction[1] <= now < direction[2]:
        return dict(empty,reason='waiting_for_direction')
    if not snap['support_valid']:
        return dict(empty,reason='ground_support_unobserved')
    heading, _, _ = direction
    pose = snap['body_pose']
    pos = np.asarray(pose['position'])
    cost = snap['traversability']
    origin, res = snap['origin'], snap['resolution']
    def cells(points):
        return np.floor((points-origin)/res).astype(int)
    def inside(x, y):
        return 0 <= x < cost.shape[1] and 0 <= y < cost.shape[0]
    start = tuple(cells(pos[:2]))
    target = tuple(cells(pos[:2]+heading*cfg['goal_distance_m']))
    sx, sy = start
    if not inside(sx,sy) or cost[sy,sx] < 0:
        return dict(empty,reason='start_ground_unobserved')
    allowed = (cost >= 0) & (cost < 100)
    # Conservatively exclude every retained non-ground return, including overhead.
    obstacles = cells(snap['obstacle_points'][:,:2])
    if len(obstacles):
        mask = np.ones_like(allowed)
        x,y = obstacles.T
        keep = (x>=0)&(x<mask.shape[1])&(y>=0)&(y<mask.shape[0])
        mask[y[keep],x[keep]] = False
        if not mask.all():
            allowed &= distance_transform_edt(mask)*res > cfg['footprint_radius_m']+res*math.sqrt(.5)
    # A body direction has no specified distance. Shorten the local horizon
    # only when the requested endpoint is outside observed terrain.
    if not inside(*target) or cost[target[1],target[0]] < 0:
        for radius in np.arange(cfg['goal_distance_m']-res, res, -res):
            trial = tuple(cells(pos[:2]+heading*radius))
            if inside(*trial) and allowed[trial[1],trial[0]]:
                target = trial
                break
    if not allowed[sy,sx]:
        return dict(empty,reason='start_blocked_or_insufficient_clearance')
    tx, ty = target
    if not inside(tx,ty) or cost[ty,tx] < 0:
        return dict(empty,reason='goal_ground_unobserved')
    if not allowed[ty,tx]:
        return dict(empty,reason='goal_blocked_or_insufficient_clearance')
    queue = [(math.dist(start,target),0.,start)]
    parent, scores = {}, {start:0.}
    deadline = time.monotonic()+cfg['planner_budget_s']
    while queue:
        if time.monotonic()>deadline:
            return dict(empty,reason='planning_timeout')
        _,g,node = heapq.heappop(queue)
        if node == target:
            break
        if g != scores[node]:
            continue
        x,y = node
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,1),(1,-1),(-1,-1)):
            nx,ny = child = (x+dx,y+dy)
            if not inside(nx,ny) or not (allowed[ny,nx] and allowed[y,nx] and allowed[ny,x]):
                continue
            score = g+math.hypot(dx,dy)*(1+cost[ny,nx]/99.)
            if score < scores.get(child,math.inf):
                scores[child],parent[child] = score,node
                heapq.heappush(queue,(score+math.dist(child,target),score,child))
    else:
        return dict(empty,reason='no_route')
    route = [target]
    while route[-1] != start:
        route.append(parent[route[-1]])
    route.reverse()
    height = np.full(cost.shape,np.nan)
    ground = snap['elevation_points']
    gx,gy = cells(ground[:,:2]).T
    height[gy,gx] = ground[:,2]
    path = [[*(origin+(np.array([x,y])+.5)*res),height[y,x]] for x,y in route]
    if not np.isfinite(path).all() or len(path)<2:
        return dict(empty,reason='insufficient_ground_or_path')
    delta = np.asarray(path[1][:2])-pos[:2]
    axis = Rotation.from_quat(pose['quaternion']).as_matrix()[:,0]
    error = math.atan2(delta[1],delta[0])-math.atan2(axis[1],axis[0])
    error = math.atan2(math.sin(error),math.cos(error))
    v = cfg['max_speed_mps']*math.cos(error) if abs(error)<.7 else 0.
    w = float(np.clip(1.6*error,-cfg['max_yaw_rate_rps'],cfg['max_yaw_rate_rps']))
    return dict(path=path,candidate=[v,w],reason='path_preview')


def publish(rospy, pubs, snap, result):
    from nav_msgs.msg import Path
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from visualization_msgs.msg import Marker
    path = Path()
    path.header.frame_id = snap['frame']
    path.header.stamp = rospy.Time.from_sec(snap['source_stamp'])
    for xyz in result['path']:
        p = PoseStamped()
        p.header = path.header
        p.pose.position.x,p.pose.position.y,p.pose.position.z = xyz
        p.pose.orientation.w = 1.
        path.poses.append(p)
    velocity = TwistStamped()
    velocity.header.stamp = path.header.stamp
    velocity.header.frame_id = snap['candidate_frame']
    velocity.twist.linear.x,velocity.twist.angular.z = result['candidate']
    label = Marker()
    label.header = path.header
    label.type = Marker.TEXT_VIEW_FACING
    label.pose.orientation.w = 1.
    body = snap.get('body_pose')
    if body:
        label.pose.position.x,label.pose.position.y,z = body['position']
        label.pose.position.z = z+.5
    label.color.r = label.color.g = label.color.a = 1.
    label.scale.z = .14
    keys = {(1,1):7,(1,0):8,(1,-1):9,(0,1):4,(0,-1):6,(-1,1):1,(-1,0):2,(-1,-1):3}
    key = keys.get(tuple(snap.get('preview_key_vector', [])[:2]))
    direction_text = f'Key {key} | ' if key is not None else ''
    label.text = direction_text + '%s   v %.2f m/s   w %.2f rad/s' % (result['reason'],*result['candidate'])
    for k,msg in [('path',path),('candidate_velocity',velocity),('plan_label',label)]:
        pubs[k].publish(msg)
