"""Private, same-host planner lease. No ROS or robot dependencies."""
import math

BIRD_SESSION_S = 60.
MAX_FORWARD = .50
MAX_YAW = .80
MAX_AGE = .50
LOCAL_MAX_FORWARD = .25

# These are transient computation or pairing gaps, never a sensor timeout,
# explicit no-route verdict, collision, cleared goal or operator veto.
PAIR_WAIT = frozenset(('deskewed_time_mismatch','voxel_odometry_time_mismatch'))
PAUSE_REASONS = PAIR_WAIT | {'route_pending','planning_timeout'}


def live_settings(settings):
    # Apply the limits BEFORE checking the swept footprint, never reshape a
    # checked twist on its way to the robot.
    if settings.get('ground_model') != 'local' or settings.get('footprint_shape') != 'rectangle':
        raise ValueError('local_ground_and_rectangular_sweep_required')
    if (settings.get('topics',{}).get('deskewed')!='/go2/native/cloud_deskewed'
            or settings['topics'].get('cloud')!='/go2/native/voxel_decoded'
            or settings.get('fixed_frame')!='odom' or not settings.get('use_latest_voxel_snapshot')
            or settings.get('history_ground_review',False) is not False):
        raise ValueError('live_requires_registered_obstacles_and_voxel_ground')
    if settings.get('sweep_horizon_s',0) < MAX_AGE:
        raise ValueError('sweep_shorter_than_motion_lease')
    return dict(settings, candidate_max_speed_mps=min(MAX_FORWARD, settings['candidate_max_speed_mps']),
                candidate_max_yaw_rps=min(MAX_YAW, settings['candidate_max_yaw_rps']),
                input_timeout_s=min(.5, settings['input_timeout_s']),
                pose_timeout_s=min(.3, settings['pose_timeout_s']))


def plan_packet(engine, snap, started, input_error):
    """A negative packet must revoke the previous plan immediately."""
    reason = snap['reason']
    packet = dict(started=started, reason=reason)
    if input_error:
        return dict(packet, reason=input_error)
    if snap.get('preview_start_xy') is not None:
        return dict(packet, reason='preview_waiting_for_ab')
    if reason in PAUSE_REASONS:
        # A pause carries no twist or renewable deadline. The receiver also
        # requires an existing, unexpired authorization for the same gesture.
        if (engine.direction is None or engine.scan is None or engine.zone_press is None
                or snap.get('start_clearance_override') or snap.get('motion_check') is not None
                or (reason not in PAIR_WAIT and (not snap['valid']
                    or snap['ground_fit']['state']!='connected'
                    or snap.get('start_evidence') not in ('assumed_start','ground_candidate')))):
            return packet
        until = min(started+MAX_AGE,engine.direction[1],engine.pose_clock.deadline,
                    engine.voxel_clock.deadline,engine.scan.clock.deadline)
        if started < until:
            packet['pause_until'] = until
        return packet
    local = reason == 'local_arc_checked'
    if not snap['valid'] or (not local and reason != 'obstacle_only_path_preview'):
        return packet
    check = snap.get('motion_check')
    if local:
        # A fresh, checked arc can only bridge an ongoing A* refresh.
        # The expiry of the last full steering decision cannot slide.
        if (engine.direction is None or engine.zone_press is None or engine.zone_error
                or snap.get('tracking_started') != started
                or not started < snap.get('guide_until',0.) <= started+MAX_AGE
                or snap.get('start_evidence') not in ('assumed_start','ground_candidate')
                or not snap.get('arc_grid_clear') or not snap.get('pursuit',{}).get('selected')
                or snap['candidate'][0] > LOCAL_MAX_FORWARD):
            return dict(packet,reason='invalid_local_arc')
    if (snap['start_clearance_override'] or snap['ground_fit']['state'] != 'connected'
            or (not local and (len(snap['path']) < 2 or
                snap['planned_distance_m'] <= engine.s['grid_resolution_m']))
            or not check or check['state'] != 'clear' or check['first_block'] is not None
            or check['requested_candidate'] != snap['candidate'] or not any(snap['candidate'])):
        return dict(packet, reason='route_only_or_at_goal')
    limits = dict(plan=min(started,snap.get("tracking_started",started))+MAX_AGE,pose=engine.pose_clock.deadline,
                  voxel=engine.voxel_clock.deadline)
    scan = getattr(engine,'scan',None)
    if (scan is None or not scan.clock.valid(started) or started >= scan.clock.deadline
            or scan.clock.last is None
            or snap.get('deskewed_stamp') != scan.clock.last):
        return dict(packet,reason='deskewed_timeout')
    limits["deskewed"] = scan.clock.deadline
    if local:
        packet['local_only'] = True
        limits['guide'] = snap['guide_until']
    if engine.direction is not None:
        limits['direction'] = engine.direction[1]
    # Prefer the sensor name when its deadline coincides with the plan cap.
    source = min(limits,key=lambda k:(limits[k], k == 'plan'))
    return dict(packet, reason='ready', deadline=limits[source], limit=source, twist=snap['candidate'],
                tracking_started=snap.get('tracking_started',started))


def checked_twist(packet, now):
    if packet.get('reason') != 'ready':
        return None
    v, w = packet['twist']
    start, end = packet['started'], packet['deadline']
    tracking = packet.get('tracking_started',start)
    if (not all(type(x) in (float, int) and math.isfinite(x) for x in (v, w, tracking, start, end))
            or not tracking <= start <= now < end <= tracking + MAX_AGE
            or (packet.get('local_only') and (v > LOCAL_MAX_FORWARD or packet.get('tracking_started') != start))
            or not 0 <= v <= MAX_FORWARD or abs(w) > MAX_YAW or not (v or w)):
        return None
    return v, 0., w
