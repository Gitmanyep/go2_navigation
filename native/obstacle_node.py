"""ROS planner. A paired live worker can receive checked plans via a private fd."""
import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
import math
import socket
from pathlib import Path
import sys
import threading
import time
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from native.marker_worker import MarkerWorker, PLAN_VISUAL_FIELDS, display_samples

SAFETY_PERIOD = 1./30.
CHECK_PERIOD = .1
MIN_CHECK_PERIOD = .05


def remaining_ms(deadline, now):
    return round((deadline-now)*1000, 2) if np.isfinite(deadline) else None


def sweep_failure(snap):
    """Capture this check, before a handoff can clear the fixed start zone."""
    from native.obstacle_plan import start_zone_contains
    sweep=snap['sweep']
    if sweep['state'] not in ('blocked','sample_limit'):
        return None
    robot=list(map(float,snap['pose']['position'][:2]))
    centre=snap['start_zone_centre_xy']
    radius=snap['start_zone_radius_m']
    result=dict(frame=snap['frame'],robot_xy=robot,mode=sweep['mode'],
                state=sweep['state'],requested_candidate=sweep['requested_candidate'],
                obstacle_source=sweep.get('obstacle_source'),
                start_zone_centre_xy=centre,start_zone_radius_m=radius,
                start_zone_pressed_at=snap['start_zone_pressed_at'],first_block=None)
    hit=sweep['first_block']
    if hit is not None:
        cell=hit['cell_xy']
        inside=None
        if centre is not None:
            inside=bool(start_zone_contains(cell[0]-centre[0],cell[1]-centre[1],
                                            snap['resolution'],radius))
        result['first_block']=dict(hit,robot_distance_m=math.dist(cell,robot),
            sample_distance_m=math.dist(cell,hit['centre_xy']),
            zone_distance_m=math.dist(cell,centre) if centre is not None else None,
            whole_cell_in_zone=inside)
    return result


def direction_receipt(received, now, age, timeout):
    """ROS age already includes the time spent in the callback queue."""
    if not math.isfinite(age) or age < -.05 or age > timeout:
        raise ValueError('direction_timestamp_invalid')
    return min(received, now - max(0., age))


def take_cloud(latest, batch, drops, events):
    """Caller holds wake. Move a newer cloud and its metadata together."""
    if events or 'cloud' not in latest:
        return
    if 'cloud' in batch:
        drops['cloud']=drops.get('cloud',0)+1
    batch['cloud']=latest.pop('cloud')
    if 'metadata' in latest:
        batch['metadata']=latest.pop('metadata')


def check_delay(start, now, latest, events):
    """Wake early on a new map or command, never run a backlog of old ticks."""
    urgent=events or 'cloud' in latest or 'direction' in latest
    return max(0.,start+(MIN_CHECK_PERIOD if urgent else CHECK_PERIOD)-now)


def scan_delay(start, now, delay, previous_deadline, check_cost, acquiring):
    """Spend at most one check budget waiting for an already queued scan."""
    if acquiring or (previous_deadline is not None and
                     previous_deadline-now <= MIN_CHECK_PERIOD+check_cost):
        return 0.
    return min(delay,max(0.,start+.025-now))


def tracking_delay(start, now, delay, deadline, cost, has_scan):
    """The motion loop is independent of the map and visual periods."""
    if has_scan:
        return 0.
    due = start + MIN_CHECK_PERIOD
    if deadline is not None and deadline > now:
        # Reserve a measured check plus dispatch time. Do not spin when
        # rechecking the same input cannot move the limiting deadline.
        due = min(due, max(start+.025, deadline-cost-.010))
    return min(delay,max(0.,due-now))


def refresh_delay(now, deadline, previous, cost, urgent):
    """Do not start a redundant search that cannot outlive the active map.
    Only wait for an in-flight replacement; never wait past the old permit.
    """
    left = deadline-now
    if urgent or previous is None or previous < deadline or not 0 < left <= cost:
        return 0.
    return left


def can_wait_without_renewal(reason, owner, request, previous_request,
                             deadline, now, input_deadline):
    """Silence is bounded by the executor's existing watchdog, never a lease."""
    return (reason in ('replan_check_clear','retarget_check_clear')
            and owner=='PLANNER' and request is not None and request==previous_request
            and deadline is not None and now < deadline <= input_deadline)


def encode_plan(packet):
    """Serialize first, then check the remaining lease immediately before send."""
    data = json.dumps(packet,allow_nan=False).encode()
    if packet['reason']=='ready' and time.monotonic() >= packet['deadline']:
        packet = dict(started=packet['started'], requested_at=packet['requested_at'],
                      reason=('plan_expired' if packet.get('limit') in ('plan','guide')
                              else 'native_input_timeout'))
        data = json.dumps(packet,allow_nan=False).encode()
    return packet, data


def lateral_error(position, reference):
    """Signed cross-track error to the nearest nonzero segment, left positive."""
    points = np.asarray(reference,float)
    if len(points)<2:
        return None
    d = np.diff(points,axis=0)
    length2 = np.sum(d*d,axis=1)
    keep = length2>1e-12
    if not keep.any():
        return None
    d, length2 = d[keep],length2[keep]
    delta = np.asarray(position)-points[:-1][keep]
    u = np.clip(np.sum(delta*d,axis=1)/length2,0.,1.)
    offset = delta-u[:,None]*d
    i = np.argmin(np.sum(offset*offset,axis=1))
    return float((d[i,0]*delta[i,1]-d[i,1]*delta[i,0])/math.sqrt(length2[i]))


class TrackingLog:
    """Hold an earlier issued reference; never feed diagnostics into control."""
    def __init__(self):
        self.reference = None

    def observe(self, snap, timing):
        pose = snap.get('pose')
        request = timing.get('requested_at')
        now = timing['mono']
        if not pose or not snap.get('valid'):
            self.reference = None
            return
        position = pose['position'][:2].tolist()
        pursuit = snap.get('pursuit',{})
        row = dict(odom_stamp=pose['stamp'],robot_xy=position,
                   quaternion=pose['quaternion'].tolist(),
                   left_gap_m=pursuit.get('left_gap_m'),right_gap_m=pursuit.get('right_gap_m'),
                   controller=snap.get('handoff'),cross_track_m=None)
        timing['tracking'] = row
        if self.reference is not None:
            gesture,started,points = self.reference
            if gesture==request and 0 < now-started <= 1.:
                row.update(reference_mono=started,cross_track_m=lateral_error(position,points))
            else:
                self.reference = None
        if 'centering' in snap:
            row.update(snap['centering'])
        if snap.get('path'):
            row['path_xy'] = [pt[:2] for pt in snap['path']]
        if request is None or timing.get('permit')!='ready' or 'path_xy' not in row:
            self.reference = None
        elif self.reference is None or now-self.reference[1]>=.75:
            # Match the measured first point used by Pure Pursuit. Keep
            # only the near segment to exclude later hairpins.
            points = [position]+row['path_xy'][1:11]
            self.reference = (request,now,points)
            row['new_reference_xy'] = points


def main():
    import rospy
    from native.obstacle_plan import ObstaclePreview, RoutePlanner
    from perception.ros_messages import pointcloud_xyz
    from sensor_msgs.msg import PointCloud2
    from nav_msgs.msg import Odometry, Path as NavPath
    from geometry_msgs.msg import PoseStamped, PointStamped, Point, TwistStamped
    from visualization_msgs.msg import Marker
    from std_msgs.msg import String, Header
    p=argparse.ArgumentParser()
    p.add_argument('--handoff-fd', type=int)
    p.add_argument('--tamago-fd', type=int)
    p.add_argument('--bird-session',action='store_true')
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--settings',type=Path,default=ROOT/'config/native_obstacle_plan.json')
    a=p.parse_args(rospy.myargv()[1:])
    settings=json.loads(a.settings.read_text())
    link=None
    if a.handoff_fd is not None:
        from control.plan_link import MAX_AGE, live_settings, plan_packet
        link=socket.socket(fileno=a.handoff_fd)
        link.setblocking(False)
        settings=live_settings(settings)
    control_status='LIVE | WAITING FOR HANDOFF' if link else 'NO CONTROL'
    engine=ObstaclePreview(settings, latch_direction_goal=link is not None, remote_start=link is not None)
    bird=session=None
    if a.bird_session:
        if a.tamago_fd is None or link is None:p.error('bird session requires local live audio')
        from native.tamago import BirdSession
        session=BirdSession()
    if a.tamago_fd is not None:
        if link is None:p.error('TAMAGO preview uses acoustic_preview.py')
        from native.tamago import TamagoBearing
        bird=TamagoBearing(settings['goal_distance_m'],a.tamago_fd)
    requested_at=None
    owner=phase=None
    last_release=-1.
    rospy.init_node('go2_obstacle_only_path_preview')
    prefix='/go2/obstacle_preview/'
    pubs={k:rospy.Publisher(prefix+k,cls,queue_size=1) for k,cls in [
        ('path',NavPath),('candidate_velocity',TwistStamped),('label',Marker),('goal',Marker),
        ('footprint',Marker),('status',String)]}

    visuals=MarkerWorker('plan')
    scans=deque(maxlen=6)
    wake=threading.Condition();latest={};events=deque(maxlen=20);metadata={};drops={}
    a.output.mkdir(parents=True,exist_ok=True)
    (a.output/'obstacle_settings.json').write_text(json.dumps(settings,indent=2)+'\n')
    log=(a.output/'obstacle_status.jsonl').open('w',buffering=1)
    inputs=(a.output/'obstacle_inputs.jsonl').open('w',buffering=1)
    timings=(a.output/'plan_timing.jsonl').open('w',buffering=1)
    def submit(kind,msg):
        item=(kind,msg,time.monotonic())
        with wake:
            if kind=='deskewed':
                if len(scans)==scans.maxlen:
                    drops[kind]=drops.get(kind,0)+1
                scans.append(item)
                wake.notify()
                return
            if kind in ('odom','cloud','metadata','direction'):
                if kind in latest:drops[kind]=drops.get(kind,0)+1
                latest[kind]=item
            else:events.append(item)
            if kind in ('cloud','floor','goal','direction'):
                wake.notify()
    subs=[
        rospy.Subscriber(settings['topics']['cloud'],PointCloud2,lambda m:submit('cloud',m),queue_size=1,buff_size=2**24),
        rospy.Subscriber('/go2/native/odom',Odometry,lambda m:submit('odom',m),queue_size=1),
        rospy.Subscriber('/go2/native/status',String,lambda m:submit('metadata',m),queue_size=1)]
    if bird is None:
        subs.extend([
            rospy.Subscriber('/go2/obstacle_preview/floor_input',PointStamped,lambda m:submit('floor',m),queue_size=1),
            rospy.Subscriber('/go2/obstacle_preview/goal_input',PoseStamped,lambda m:submit('goal',m),queue_size=1),
            rospy.Subscriber('/go2/navigation/direction',String,lambda m:submit('direction',m),queue_size=1)])
    if engine.scan:
        subs.append(rospy.Subscriber(settings['topics']['deskewed'],PointCloud2,
            lambda m:submit('deskewed',m),queue_size=4,buff_size=2**22))
    next_report=0.;last_input_error=None;direction_seq={};command_ids={}
    # Keep exactly one fit in flight. Incoming clouds overwrite a single
    # latest slot, never an unbounded executor queue.
    fitter=ThreadPoolExecutor(max_workers=1,thread_name_prefix='ground') if link else None
    searches=ThreadPoolExecutor(max_workers=1,thread_name_prefix='route') if link else None
    planner=RoutePlanner(searches) if searches else None
    next_visual=0.
    pending=None
    fit_start=None
    check_cost=0.

    def fit_done(_):
        with wake:
            wake.notify()

    if planner:
        planner.notify = fit_done

    def commit_pending():
        nonlocal pending, map_ms, stages, last_input_error
        try:
            update=pending.result()
            commit_start=time.monotonic()
            accepted=engine.commit_cloud(update,commit_start)
            if not accepted:
                last_input_error=last_input_error or engine.last_error or 'native_input_timeout'
            stages=dict(cloud_queue_ms=remaining_ms(fit_start,update.mono),
                        cloud_prepare_ms=remaining_ms(update.fit_started,fit_start),
                        cloud_worker_ms=remaining_ms(update.fit_finished,update.fit_started),
                        cloud_wait_ms=remaining_ms(commit_start,update.fit_finished),
                        cloud_commit_ms=remaining_ms(time.monotonic(),commit_start),
                        source_lag_ms=remaining_ms(update.mono+update.clock.timeout,update.clock.deadline))
        except (ValueError,KeyError,TypeError) as exc:
            engine._reject_cloud(exc)
            last_input_error='cloud:'+str(exc)
        pending=None
        map_ms=round(1000*(time.monotonic()-fit_start),2)

    def input_one(item):
        nonlocal last_input_error,metadata,pending,fit_start
        kind,m,mono=item
        error=command=vector=None
        try:
            if kind=='odom':
                pp,q=m.pose.pose.position,m.pose.pose.orientation
                if not engine.pose_input(m.header.stamp.to_sec(),[pp.x,pp.y,pp.z],
                                         [q.x,q.y,q.z,q.w],m.header.frame_id,m.child_frame_id,mono):
                    raise ValueError(engine.last_error)
                if bird is not None:bird.pose(mono,engine.pose)
            elif kind=='deskewed':
                engine.scan.observe(m.header.stamp.to_sec(),m.header.frame_id,pointcloud_xyz(m),mono)
            elif kind=='cloud':
                fit_start=time.monotonic()
                if len(m.data)>32000000:raise ValueError('oversized_voxel_message')
                info=metadata.get('details',{}).get('voxel_decoded',{})
                size=info.get('resolution_m') if info.get('frame')==m.header.frame_id else None
                initializing=engine.floor_source=='searching'
                result=engine.cloud_input(m.header.stamp.to_sec(),pointcloud_xyz(m),
                                          m.header.frame_id,mono,size,executor=fitter)
                if fitter and result:
                    pending=result
                    pending.add_done_callback(fit_done)
                if initializing and engine.floor_source=='auto':
                    inputs.write(json.dumps(dict(kind='auto_floor',mono=engine.reset_mono,
                        anchor_xyz=engine.ground_anchor.tolist(),area_centre=engine.area_centre.tolist(),
                        source_stamp=engine.source_stamp))+'\n')
            elif kind=='metadata':
                if len(m.data)<100000:metadata=json.loads(m.data)
            elif kind=='floor':
                engine.set_floor(m.point.z,m.header.frame_id,[m.point.x,m.point.y],mono=mono)
            elif kind=='goal':
                engine.set_goal([m.pose.position.x,m.pose.position.y],m.header.frame_id)
            elif kind=='direction':
                if len(m.data)>100000:raise ValueError('oversized_direction')
                d=json.loads(m.data)
                if d.get('source_id')!='operator' or d.get('frame_id')!='body' or d.get('kind')!='direction':
                    raise ValueError('operator_body_direction_required')
                now=time.monotonic()
                age=rospy.Time.now().to_sec()-float(d['stamp_sec'])
                receipt=direction_receipt(mono,now,age,settings['direction_timeout_s'])
                key=(d['source_id'],d['session_id']);seq=d['seq']
                if type(seq) is not int or seq<=direction_seq.get(key,-1):raise ValueError('direction_replay')
                if len(direction_seq)>100:raise ValueError('too_many_direction_sessions')
                direction_seq[key]=seq
                command = d.get('command_id')
                vector = d['vector'] if d.get('valid') else [0,0,0]
                if command is not None:
                    previous = command_ids.get(key)
                    if (type(command) is not int or command < 0 or
                            previous and (command < previous[0] or
                            (command == previous[0] and vector != previous[1]))):
                        raise ValueError('invalid_direction_command')
                    command_ids[key] = (command,vector)
                elif key in command_ids:
                    raise ValueError('missing_direction_command')
                engine.set_direction(vector,receipt,command=(key,command) if command is not None else None)
        except (ValueError,KeyError,TypeError) as exc:
            error=last_input_error=kind+':'+str(exc)
            if kind=='deskewed':
                engine.scan.reject(exc)
            if kind=='cloud':engine.voxel_clock.invalidate(last_input_error)
            if kind=='odom':
                engine.pose_clock.invalidate(last_input_error)
                if bird is not None:
                    bird.poses.clear()
                    bird.clear('invalid_odom')
            if kind in ('cloud','odom'):
                engine.floor_samples.clear()
            if kind=='goal' or (kind=='direction' and engine.direction is not None):
                engine.goal=engine.direction=None
                engine.direction_command=engine.direction_target=None
        if kind in ('floor','goal','direction'):
            inputs.write(json.dumps(dict(kind=kind,mono=mono,error=error,floor_z=engine.floor_z,
                command_id=command if not error else None,vector=vector if not error else None,
                area_centre=engine.area_centre.tolist() if engine.area_centre is not None else None,
                goal=engine.goal.tolist() if engine.goal is not None else None))+'\n')
    start=0.
    previous_send=previous_deadline=previous_request=None
    waiting_route=False
    skipped_ready=0
    skipped_ms=0.
    scan_trace=deque(maxlen=32)
    deferred=deque(maxlen=8)
    last_scan_receive=None
    last_used_stamp=None
    tracking=TrackingLog()
    previous_failure=None
    display_source = samples = None
    reported_rolls=0
    try:
        while not rospy.is_shutdown():
            with wake:
                # A new cloud or operator input can advance the next check.
                # Odom alone is sampled at 10 Hz. Never catch up missed ticks.
                while not rospy.is_shutdown():
                    now=time.monotonic()
                    if pending is not None and pending.done():break
                    if planner and planner.finished():break
                    if fitter and pending is None and 'cloud' in latest:break
                    delay=check_delay(start,now,latest,events or scans)
                    if owner=='PLANNER':
                        delay=tracking_delay(start,now,delay,previous_deadline,check_cost,bool(scans))
                        delay=min(delay,max(0.,start+SAFETY_PERIOD-now))
                        if planner.dispatched and not waiting_route:
                            delay=min(delay,max(0.,planner.dispatched[1]+MIN_CHECK_PERIOD-now))
                    elif scans:
                        delay=scan_delay(start,now,delay,previous_deadline,check_cost,
                                         requested_at is not None and owner=='MANUAL')
                    if pending is not None and delay<=0 and owner!='PLANNER':
                        delay=refresh_delay(now,engine.voxel_clock.deadline,previous_deadline,
                                            check_cost,events or scans or 'direction' in latest)
                    if delay<=0:break
                    wake.wait(delay)
                if rospy.is_shutdown():break
                start=time.monotonic()
                scan_batch=list(scans);scans.clear()
                batch=dict(latest);latest.clear();commands=list(events);events.clear();dropped=dict(drops)
                if pending is not None and not pending.done() and 'cloud' in batch:
                    latest['cloud']=batch.pop('cloud')
            last_input_error=None
            for k in ('odom','metadata'):
                if k in batch:input_one(batch[k])
            for e in commands:
                if e[0]=='floor':input_one(e)
            map_ms=None
            stages={}
            if pending is not None and pending.done():
                commit_pending()
            # A newer frame may have arrived while committing a snapshot.
            # Take the latest available observation, without queuing old fits.
            if pending is None and fitter:
                batch.pop('metadata',None)  # already consumed
                with wake:
                    take_cloud(latest,batch,drops,events)
                if 'metadata' in batch:input_one(batch['metadata'])
            if 'cloud' in batch:
                input_one(batch['cloud'])
                if pending is None:
                    map_ms=round(1000*(time.monotonic()-fit_start),2)
                    # Standalone preview and initial floor selection still
                    # run synchronously. Sample arrivals during that work.
                    with wake:
                        newer_pose=latest.pop('odom',None)
                        if 'direction' in latest and not events and not commands:
                            batch['direction']=latest.pop('direction')
                    if newer_pose is not None:input_one(newer_pose)
            # Commit and preparing a new fit can take most of a scan period.
            # Include arrivals during that work without crossing a reset.
            with wake:
                if not events:
                    scan_batch.extend(scans)
                    scans.clear()
                    newer_pose=latest.pop('odom',None)
                else:
                    newer_pose=None
            if newer_pose is not None:input_one(newer_pose)
            scan_start=time.monotonic()
            for item in scan_batch:
                if item[2]>engine.reset_mono:
                    input_one(item)
                    last_scan_receive=item[2]
                    scan_trace.append(dict(source_stamp=item[1].header.stamp.to_sec(),
                                           received=item[2],processed=time.monotonic()))
            # The worker may have finished during scan decoding. Consume
            # at most one update per cycle before the expensive sweep.
            if map_ms is None and pending is not None and pending.done():
                commit_pending()
            # A scan-only tick can cross the next voxel arrival. Start its
            # fit before the search instead of leaving the worker idle.
            if fitter and pending is None and 'cloud' not in batch and not commands:
                late={}
                with wake:
                    take_cloud(latest,late,drops,events)
                if 'metadata' in late:input_one(late['metadata'])
                if 'cloud' in late:input_one(late['cloud'])
            if 'direction' in batch:input_one(batch['direction'])
            for e in commands:
                if e[0]!='floor':input_one(e)
            if link:
                # Consume the private handoff state before computing a plan.
                # Both processes use the same host monotonic clock.
                while True:
                    try:
                        reply=link.recv(1024)
                    except BlockingIOError:
                        break
                    if not reply:
                        raise ConnectionError('handoff_disconnected')
                    state=json.loads(reply)
                    if state.get('released_at', -1.) > last_release:
                        last_release=state['released_at']
                        planner.invalidate()
                        previous_request=previous_deadline=None
                    owner=state['owner']
                    phase=state.get('phase',owner)
                    control_status='LIVE | '+' | '.join((phase,state['remote'],state['plan']))
                    if phase=='PAUSED':
                        planner.dispatched=None
                    pressed_at=state['pressed_at']
                    requested_at=state['requested_at']
                    if requested_at is not None and not (
                            pressed_at is not None and 0 <= pressed_at <= requested_at <= time.monotonic()):
                        raise ValueError('invalid_handoff_timestamps')
                    if pressed_at != engine.zone_press:
                        # Never carry a twist or in-flight route across A+B
                        # sessions. The keypad task and odom target survive.
                        planner.invalidate()
                        previous_request=previous_deadline=None
                        engine.remote_start_zone(pressed_at)
                        centre=engine.start_zone_centre
                        inputs.write(json.dumps(dict(kind='start_zone',mono=time.monotonic(),
                            pressed_at=pressed_at,error=engine.zone_error,
                            centre_xy=centre.tolist() if centre is not None else None))+'\n')
            if planner:
                planner.tracking = owner=='PLANNER'
            if bird is not None:
                bird.drain()
                if not engine.pose_clock.valid(time.monotonic()) or engine.pose_clock.restart_required:
                    bird.poses.clear()
                    bird.clear('odom_timeout')
                if session:
                    session.prepare(engine,bird,requested_at)
                else:
                    engine.set_tamago_target(bird)
                planned_version=bird.version
            plan_start=time.monotonic()
            snap=engine.snapshot(plan_start,planner=planner)
            if bird is not None:
                # A revocation arriving during search must veto even a ready
                # result. Newer audio cannot extend this snapshot's deadline.
                bird.drain()
                veto=(session.review(engine,bird,snap,time.monotonic()) if session
                      else bird.veto(engine.zone_press))
                if requested_at is not None and engine.zone_press is None:
                    veto='tamago_reconfirm_ab'
                if session is None and bird.version!=planned_version:
                    veto='tamago_target_changed'
                if veto:
                    last_input_error=veto if veto in ('tamago_mic_not_ready','tamago_reconfirm_ab','tamago_stream_invalid') else (last_input_error or engine.zone_error or veto)
                    snap.update(path=[],goal=None,candidate=[0.,0.],reason=veto)
                snap['tamago']=bird.status(time.monotonic())
                if session:
                    snap['tamago'].update(session.status(time.monotonic()))
            computed=time.monotonic()
            if 'search_ms' in snap:
                check_cost=min(.10,max(.85*check_cost,computed-plan_start))
            if link:
                packet=plan_packet(engine,snap,plan_start,last_input_error or engine.zone_error)
                limiter=packet.get('limit')
                snap['navigation_task']=engine.navigation_task(plan_start,snap['reason'])
                # Local-only renewal is restricted to the current active request.
                if packet.get('local_only'):
                    if (owner!='PLANNER' or phase!='TRACKING' or requested_at is None
                            or requested_at!=previous_request or previous_deadline is None
                            or computed>=previous_deadline):
                        packet=dict(started=plan_start,reason='local_without_tracking')
                # The paired worker still checks the remote and original
                # deadline independently, including while A* is running.
                waiting_route=False
                if packet['reason'] in ('retarget_check_clear','replan_check_clear'):
                    valid_until=min(engine.pose_clock.deadline,engine.voxel_clock.deadline,
                                    engine.scan.clock.deadline,engine.direction[1])
                    waiting_route=can_wait_without_renewal(packet['reason'],owner,requested_at,
                        previous_request,previous_deadline,time.monotonic(),valid_until)
                    if waiting_route:
                        timings.write(json.dumps(dict(mono=computed,reason=packet['reason'],
                            command_id=snap.get('command_id'),permit='not_renewed',
                            requested_at=requested_at,route_review=snap['route_review'],
                            navigation_task=snap['navigation_task'],
                            motion_check=snap.get('motion_check'),
                            sweep=snap['sweep']['state'],route_worker_pending=bool(planner.pending),
                            previous_left_ms=remaining_ms(previous_deadline,computed)))+'\n')
                        continue
                    packet['reason']='replan_wait_not_permitted'
                # A completed replacement takes priority over a positive
                # decision on its predecessor. Never suppress a veto.
                if packet['reason']=='ready' and pending is not None and pending.done():
                    skipped_ready+=1
                    skipped_ms+=1000*(computed-plan_start)
                    deferred.append(dict(started=plan_start,computed=computed,deadline=packet['deadline'],
                                         deskewed_stamp=snap.get('deskewed_stamp')))
                    continue
                packet['requested_at']=requested_at
                packet['dispatch']=time.monotonic()
                packet,data=encode_plan(packet)
                link.send(data)
                sent=time.monotonic()
                if packet['reason']=='ready':
                    waiting_route=bool(packet.get('local_only'))
                    if session and requested_at is not None:
                        session.commit(engine,snap)
                    planner.sent(snap)
                    planner.submit_refresh()
                elif packet['reason']=='route_pending':
                    # Keep the A* worker but discard the last nonzero twist.
                    planner.dispatched=None
                else:
                    planner.invalidate()
                snap.update(handoff=control_status,plan_permit=packet['reason'],requested_at=requested_at)
            else:
                sent=computed
            timing=dict(mono=sent,source_stamp=snap['source_stamp'],reason=snap['reason'],
                        roll_pending=snap['roll_pending'],roll_count=snap['roll_count'],
                        interval_ms=round(1000*(sent-previous_send),2) if previous_send is not None else None,
                        cloud_update_ms=map_ms,fit_pending=pending is not None,
                        check_ms=round(1000*(computed-plan_start),2),
                        pose_left_ms=remaining_ms(engine.pose_clock.deadline,sent),
                        voxel_left_ms=remaining_ms(engine.voxel_clock.deadline,sent),
                        direction_left_ms=remaining_ms(engine.direction[1],sent) if engine.direction is not None else None)
            if engine.scan:
                stamp=snap.get('deskewed_stamp')
                if scan_trace:
                    timing['scan_trace']=list(scan_trace)
                    scan_trace.clear()
                if deferred:
                    timing['deferred_ready']=list(deferred)
                    deferred.clear()
                timing.update(scan_received=last_scan_receive,scan_batch=len(scan_batch),
                    scan_drops=dropped.get('deskewed',0),skipped_ready=skipped_ready,
                    skipped_check_ms=round(skipped_ms,2),
                    scan_queue_ms=remaining_ms(scan_start,last_scan_receive) if scan_batch and last_scan_receive else None,
                    scan_source_gap_ms=remaining_ms(stamp,last_used_stamp) if stamp and last_used_stamp else None)
                skipped_ready=0
                skipped_ms=0.
                if stamp:last_used_stamp=stamp
                timing['deskewed_left_ms']=remaining_ms(engine.scan.clock.deadline,sent)
                for field in ('deskewed_stamp','deskewed_skew_ms','deskewed_obstacle_cells',
                              'deskewed_only_cells','shared_obstacle_cells','structure_unknown_cells',
                              'deskewed_unreferenced_cells','inflated_cells','footprint_inflation_m'):
                    timing[field]=snap.get(field)
            timing.update(command_id=snap.get('command_id'),direction_target=snap.get('direction_target'),
                          route_worker_pending=bool(planner and planner.pending),
                          tracking_rechecked=snap.get('tracking_rechecked',False))
            if 'route_review' in snap:
                timing['route_review']=snap['route_review']
            timing.update(stages)
            if map_ms is not None:
                timing.update(cloud_drops=dropped.get('cloud',0),
                              centre_recovered=engine.ground_fit.get('centre_recovered',0),
                              planes_reused=engine.ground_fit.get('planes_reused',0))
            timing.update(start_zone_unknown_cells=snap.get('start_zone_unknown_cells'),
                          sweep_ms=snap['sweep'].get('compute_ms'))
            if reported_rolls!=snap['roll_count']:
                timing.update(roll_centre_xy=engine.area_centre.tolist(),
                              roll_source_stamp=snap['last_roll_stamp'])
                reported_rolls=snap['roll_count']
            if link:
                deadline=packet.get('deadline')
                timing.update(permit=packet['reason'],requested_at=requested_at,
                              navigation_task=snap['navigation_task'],
                              local_only=bool(packet.get('local_only')),plan_cap_ms=MAX_AGE*1000,
                              tracking_left_ms=remaining_ms(packet['tracking_started']+MAX_AGE,sent)
                                  if 'tracking_started' in packet else None,
                              guide_until=snap.get('guide_until'),route_retry=snap.get('route_retry'),
                              pause_until=packet.get('pause_until'),
                              deadline_source=limiter,started=plan_start,
                              dispatch_ms=remaining_ms(sent,computed),
                              plan_left_ms=remaining_ms(deadline,sent) if deadline is not None else None,
                              previous_left_ms=remaining_ms(previous_deadline,sent) if previous_deadline is not None else None)
                previous_deadline=deadline
                previous_request=requested_at if deadline is not None else None
            previous_send=sent
            # The plan packet is already sent. Never wait for the 1 Hz report
            # to persist a failure, even if it lasts for only a single check.
            if 'route_reused' in snap:
                timing.update(route_reused=snap['route_reused'],reference_age_ms=snap.get('reference_age_ms'),
                              reference_stamp=snap.get('reference_stamp'),search_ms=snap['search_ms'])
            if 'edt' in snap:
                timing['edt'] = snap['edt']
                timing['route_metrics'] = snap['route_metrics']
            if 'pursuit' in snap:
                timing['pursuit'] = snap['pursuit']
            tracking.observe(snap,timing)
            failure=sweep_failure(snap)
            failure_key=None
            if failure is not None:
                timing['sweep_failure']=failure
                hit=failure['first_block']
                failure_key=(requested_at,failure['start_zone_pressed_at'],failure['state'],
                             hit['kind'] if hit else None)
            new_failure=failure_key is not None and failure_key!=previous_failure
            previous_failure=failure_key
            timings.write(json.dumps(timing,allow_nan=False)+'\n')
            header=Header(frame_id=snap['frame'],stamp=rospy.Time.from_sec(snap['source_stamp']))
            path=NavPath(header=header)
            for xyz in snap['path']:
                pose=PoseStamped(header=header);pose.pose.orientation.w=1.
                pose.pose.position.x,pose.pose.position.y,pose.pose.position.z=xyz
                path.poses.append(pose)
            pubs['path'].publish(path)
            velocity=TwistStamped();velocity.header.frame_id=settings['body_frame'];velocity.header.stamp=header.stamp
            velocity.twist.linear.x,velocity.twist.angular.z=snap['candidate']
            pubs['candidate_velocity'].publish(velocity)
            # Prepare only after the private motion packet has been sent.
            # Bound serialization of dense marker layers independently of
            # pose checks. Path, stop signals and timing logs remain per tick.
            short = (previous_deadline is not None and
                     previous_deadline-sent <= check_cost+MIN_CHECK_PERIOD)
            if (sent>=next_visual and (not short or sent>=next_visual+.08)) or new_failure or (not snap['valid'] and display_source is not None):
                next_visual=sent+.40
                if engine.display_returns is not display_source:
                    display_source = engine.display_returns if snap['valid'] else None
                    samples = display_samples(display_source)
                visual = {k:snap.get(k) for k in PLAN_VISUAL_FIELDS}
                if engine.corridor_sample is not None:
                    visual['corridor'] = (str(a.output/'corridor.jsonl'),engine.corridor_sample)
                visual['display_samples'] = samples if snap['valid'] else None
                visuals.offer(plan_start,snap['frame'],snap['source_stamp'],engine.voxel_size,visual)
            label=Marker(header=header,ns='obstacle_preview_label',type=Marker.TEXT_VIEW_FACING)
            label.pose.orientation.w=1.;label.scale.z=.12;label.color.r=label.color.g=label.color.a=1.
            if snap['pose']:
                label.pose.position.x,label.pose.position.y,z=snap['pose']['position'];label.pose.position.z=z+.7
            label.text=control_status+'\n'+snap['ground_model'].upper()+' GROUND | '+snap['reason']+'   v %.2f   w %.2f'%tuple(snap['candidate'])
            if bird is not None:
                label.text+='\nTAMAGO | '+bird.reason
                if session and requested_at is not None:
                    label.text+=' | ARMED | '+session.state
                if bird.body is not None:
                    label.text+=' %+.1f deg'%math.degrees(math.atan2(bird.body[1],bird.body[0]))
            if link:
                task=snap['navigation_task']
                label.text+='\nTASK '+task['state']
                if snap.get('rolling_direction_goal'):
                    label.text+=' | ROLLING'
                if snap['reason']=='local_arc_checked':
                    label.text+=' | LOCAL ARC'
                if task.get('command_id') is not None:
                    label.text+=' #'+str(task['command_id'])
            if snap['floor_source']=='searching':
                label.text+='\nAUTO FLOOR %d/3'%snap['floor_confirmation_frames']
                if bird is None:label.text+=' | Publish Point: manual'
            elif snap['floor_z'] is not None:
                label.text+='\n%s FLOOR %.2f m'%(snap['floor_source'].upper(),snap['floor_z'])
            if snap['valid'] and snap['start_zone_centre_xy'] is not None:
                label.text+='\nFIXED START %.2f m | assumed %d cells'%(snap['start_zone_radius_m'],snap['assumed_start_cells'])
            if snap.get('preview_start_xy') is not None:
                label.text+='\nPREVIEW ONLY | A+B TO AUTHORIZE'
            if 'pursuit' in snap:
                pp = snap['pursuit']
                label.text+='\nPP %.2f m | %s | checked %d/%d'%(
                    pp['lookahead_m'], pp['selected'] or 'STOP',
                    len(pp['attempts']), pp['proposals'])
            if snap['start_clearance_override']:
                label.text+='\nSTART IN CLEARANCE | ROUTE ONLY | ZERO VELOCITY'
                label.color.g=.55
            if snap['ground_coverage_ratio'] is not None:
                label.text+='\nGround %.1f%%'%(100*snap['ground_coverage_ratio'])
                label.text+=' | Mixed %d'%snap['structure_unknown_cells']
                label.text+=' | '+snap['ground_fit']['state']
                fit=snap['ground_fit']
                if 'refined_cells' in fit:
                    label.text+='\n9x9 %d/%d | Fit %.1f ms | P95 %.1f ms'%(
                        fit['refined_cells'],fit['refine_candidates'],fit['compute_ms'],fit['compute_p95_ms'])
                if 'body_candidates' in fit:
                    label.text+='\nBody %d/%d | Sweep %d/%d'%(
                        fit['body_refined'],fit['body_candidates'],fit['sweep_refined'],fit['sweep_candidates'])
            if 'deskewed_obstacle_cells' in snap:
                label.text+='\nScan %d | Both %d | No ref %d | Skew %.0f ms'%(
                    snap['deskewed_obstacle_cells'],snap['shared_obstacle_cells'],
                    snap['deskewed_unreferenced_cells'],snap['deskewed_skew_ms'])
            if snap['planned_distance_m'] is not None:
                label.text+=' | Path end %.2f m'%snap['planned_distance_m']
                if 'min_distance_m' in snap.get('edt', {}):
                    label.text+=' | EDT min %.2f m'%snap['edt']['min_distance_m']
                if snap.get('goal_selection') == 'reachable_local':
                    label.text+='\nLOCAL GOAL | requested cell: '+snap['requested_goal_evidence']
            sweep=snap['sweep']
            if 'mode' in sweep:
                label.text+='\nRect advisory %s | %s'%(sweep['mode'],sweep['state'])
                if sweep['first_block']:
                    hit=failure['first_block']
                    zone={None:'OFF',True:'IN',False:'OUT'}[hit['whole_cell_in_zone']]
                    label.text+=' | %s %.2fm | Zone %s'%(
                        hit['kind'],hit['robot_distance_m'],zone)
            pubs['label'].publish(label)
            goal=Marker(header=header,ns='obstacle_preview_goal',type=Marker.SPHERE)
            goal.action=Marker.ADD if snap['goal'] is not None and snap['valid'] else Marker.DELETE
            goal.pose.orientation.w=1.;goal.scale.x=goal.scale.y=goal.scale.z=.15;goal.color.r=goal.color.g=goal.color.a=1.
            if goal.action==Marker.ADD:
                goal.pose.position.x,goal.pose.position.y=snap['goal'];goal.pose.position.z=snap['floor_z']+.08
            pubs['goal'].publish(goal)
            footprint=Marker(header=header,ns='assumed_safe_start_footprint',type=Marker.LINE_STRIP)
            footprint.pose.orientation.w=1.;footprint.scale.x=.025;footprint.color.g=footprint.color.a=1.
            footprint.action=Marker.DELETE
            if snap['pose'] and snap['floor_z'] is not None:
                from scipy.spatial.transform import Rotation
                rotation=Rotation.from_quat(snap['pose']['quaternion']).as_matrix()[:2,:2]
                length=settings.get('robot_length_m',.67)/2;width=settings.get('robot_width_m',.36)/2
                for xy in ((length,width),(length,-width),(-length,-width),(-length,width),(length,width)):
                    pt=rotation@np.asarray(xy)+snap['pose']['position'][:2]
                    footprint.points.append(Point(pt[0],pt[1],snap['floor_z']+.12))
                footprint.action=Marker.ADD
            pubs['footprint'].publish(footprint)
            status={k:v for k,v in snap.items() if k not in ('grid','pose','origin','path','assumed_start','uncertain','sweep_visual')}
            status.update(path_points=len(snap['path']),input_error=last_input_error,queue_drops=dropped,
                          timing=timing,marker_worker_alive=visuals.process.is_alive(),marker_queue_drops=visuals.drops,
                          received_voxels=engine.received_points,ground_candidate_voxels=engine.ground_points,
                          excluded_above_envelope_voxels=engine.out_of_envelope_points,
                          floor_z=engine.floor_z,area_centre=engine.area_centre.tolist() if engine.area_centre is not None else None)
            pubs['status'].publish(String(data=json.dumps(status,allow_nan=False)))
            if start>=next_report or new_failure:
                log.write(json.dumps(status,allow_nan=False)+'\n')
                print('OBSTACLE_PREVIEW',snap['reason'],'path',len(snap['path']),'candidate',snap['candidate'],flush=True)
                next_report=start+1.
    finally:
        if bird is not None:bird.link.close()
        if link:
            link.close()
        if searches:searches.shutdown(wait=True)
        if fitter:fitter.shutdown(wait=True)
        visuals.close()
        for sub in subs:sub.unregister()
        log.close();inputs.close();timings.close()


if __name__=='__main__':main()
