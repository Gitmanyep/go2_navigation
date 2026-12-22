"""Isolated ROS1/ROS2 acoustic RViz view. Publishes markers, path and status only."""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import socket
import sys
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from native.acoustic import Bearing
from native.obstacle_plan import ObstaclePreview
from perception.ros_messages import pointcloud_xyz

PREFIX = '/go2/acoustic_preview/'


def stamp(msg):
    t = msg.header.stamp
    return t.to_sec() if hasattr(t, 'to_sec') else t.sec + t.nanosec * 1e-9


class Preview:
    def __init__(self, settings, rotation=None):
        self.engine = ObstaclePreview(settings, latch_direction_goal=True)
        if self.engine.scan is None:
            raise ValueError('acoustic_preview_requires_deskewed')
        self.sound = Bearing(settings['goal_distance_m'], rotation)
        self.lock = threading.Lock()
        self.inbox = {k: deque(maxlen=n) for k,n in
                      [('pose',128), ('metadata',1), ('voxel',1), ('scan',6)]}
        self.size = None

    def submit(self, kind, msg):
        with self.lock:
            self.inbox[kind].append((time.monotonic(),msg))

    def consume(self):
        with self.lock:
            batch = {k:list(q) for k,q in self.inbox.items()}
            for q in self.inbox.values():
                q.clear()
        e = self.engine
        for mono,m in batch['pose']:
            p, q = m.pose.pose.position, m.pose.pose.orientation
            if e.pose_input(stamp(m), [p.x,p.y,p.z], [q.x,q.y,q.z,q.w],
                            m.header.frame_id, m.child_frame_id, mono):
                self.sound.pose(mono,e.pose)
            else:
                self.sound.poses.clear()
                self.sound.clear('invalid_odom')
        for _,m in batch['metadata']:
            try:
                item = json.loads(m.data)['details']['voxel_decoded']
                if item['frame'] == e.s['fixed_frame']:
                    self.size = float(item['resolution_m'])
            except (KeyError, TypeError, ValueError, OverflowError):
                self.size = None
        for kind in ('voxel','scan'):
            for mono,m in batch[kind]:
                if mono <= e.reset_mono:
                    continue
                try:
                    if len(m.data) > 32000000:
                        raise ValueError('oversized_cloud')
                    points = pointcloud_xyz(m)
                    if kind == 'voxel':
                        e.cloud_input(stamp(m),points,m.header.frame_id,mono,self.size)
                    else:
                        e.scan.observe(stamp(m),m.header.frame_id,points,mono)
                except (ValueError, TypeError, OverflowError) as exc:
                    if kind == 'scan':
                        e.scan.reject(exc)
                    else:
                        e.voxel_clock.invalidate(str(exc))

    def plan(self):
        e, sound = self.engine, self.sound
        start = time.monotonic()
        sound.expire(start)
        snap = e.snapshot(start, preview_target_xy=sound.target)
        now = time.monotonic()
        sound.expire(now)
        if not e.pose_clock.valid(now) or e.pose_clock.restart_required:
            sound.poses.clear()
            if sound.target is not None:
                sound.clear('odom_timeout')
        if sound.target is None or not snap['valid'] or not (
                e.voxel_clock.valid(now) and e.scan.clock.valid(now)):
            snap['path'] = []
            snap['goal'] = None
            if snap['valid'] and sound.target is not None:
                snap['reason'] = 'inputs_expired_during_plan'
        status = sound.status(now)
        status.update(plan=snap['reason'], path_points=len(snap['path']),
                      goal_xy=snap['goal'], selection=snap.get('goal_selection'),
                      check_ms=round((now-start)*1000,2), preview_only=True)
        return snap, status


def render(snap, status, header, lifetime):
    """Use robot-relative RViz geometry even with no TF tree on the laptop."""
    from visualization_msgs.msg import Marker, MarkerArray
    from geometry_msgs.msg import Point, PoseStamped
    from nav_msgs.msg import Path as NavPath
    from std_msgs.msg import Header
    view = MarkerArray()
    route = NavPath()
    route.header = header

    def point(x,y,z):
        return Point(x=float(x),y=float(y),z=float(z))

    def marker(name, kind, rgb, scale):
        m = Marker()
        m.header = Header(frame_id='base_link', stamp=header.stamp)
        m.ns, m.type, m.action = name, kind, Marker.DELETE
        m.pose.orientation.w = 1.
        m.color.r,m.color.g,m.color.b,m.color.a = (*rgb,1.)
        m.scale.x,m.scale.y,m.scale.z = scale
        m.lifetime = lifetime
        view.markers.append(m)
        return m

    arrow = marker('bearing', Marker.ARROW,(1.,.29,.65),(.045,.15,.22))
    line = marker('route', Marker.LINE_STRIP,(.05,.93,1.),(.055,0.,0.))
    goal = marker('local_goal', Marker.SPHERE,(1.,.84,.08),(.18,.18,.18))
    label = marker('status', Marker.TEXT_VIEW_FACING,(1.,1.,1.),(0.,0.,.115))
    label.action = Marker.ADD
    label.pose.position = point(-.55,0.,.38)
    label.text = 'ACOUSTIC PREVIEW  |  NO CONTROL\n' + status['state'] + '  |  ' + status['plan']
    body = status['body_unit']
    if body is not None:
        direction = np.asarray(body)
        if status['filtered_odom'] is not None:
            pose = snap['pose']
            inv = Rotation.from_quat(pose['quaternion']).inv()
            direction = inv.apply([*status['filtered_odom'],0.])
            def relative(xyz):
                return point(*inv.apply(np.asarray(xyz)-pose['position']))
            if snap['goal'] is not None:
                goal.pose.position = relative([*snap['goal'],snap['floor_z']+.16])
                goal.action = Marker.ADD
            for xyz in snap['path']:
                item = PoseStamped()
                item.header = header
                item.pose.orientation.w = 1.
                item.pose.position = point(*xyz)
                route.poses.append(item)
                line.points.append(relative(xyz))
            if len(line.points)>1:
                line.action = Marker.ADD
        arrow.action = Marker.ADD
        arrow.points = [point(0,0,.1), point(*(direction*1.3+[0.,0.,.1]))]
        label.text += '\n%+.1f deg (left +)' % math.degrees(math.atan2(direction[1],direction[0]))
    return view, route


def run(args, sock, settings):
    from nav_msgs.msg import Odometry, Path as NavPath
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String, Header
    from visualization_msgs.msg import MarkerArray
    rotation = json.loads(args.mic_rotation_file.read_text()) if args.mic_rotation_file else None
    app = Preview(settings, rotation)
    if args.tamago_fd is not None:
        from native.tamago import TamagoBearing
        app.sound = TamagoBearing(settings['goal_distance_m'], args.tamago_fd)
    name = 'go2_acoustic_preview'
    if args.ros2:
        import rclpy
        from rclpy.duration import Duration
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        rclpy.init(args=[])
        node = rclpy.create_node(name)
        def subscribe(topic, cls, fn, depth):
            qos = QoSProfile(depth=depth, reliability=ReliabilityPolicy.BEST_EFFORT)
            return node.create_subscription(cls,topic,fn,qos)
        def publisher(topic, cls):
            return node.create_publisher(cls,topic,1)
        def now():
            return node.get_clock().now().to_msg()
        alive = rclpy.ok
        lifetime = Duration(seconds=.35).to_msg()
    else:
        import rospy
        rospy.init_node(name)
        def subscribe(topic, cls, fn, depth):
            return rospy.Subscriber(topic,cls,fn,queue_size=depth,buff_size=2**24)
        def publisher(topic, cls):
            return rospy.Publisher(topic,cls,queue_size=1)
        now = rospy.Time.now
        def alive():
            return not rospy.is_shutdown()
        lifetime = rospy.Duration(.35)
    markers = publisher(PREFIX+'markers',MarkerArray)
    paths = publisher(PREFIX+'path',NavPath)
    reports = publisher(PREFIX+'status',String)
    topics = settings['topics']
    subs = [subscribe(topic,cls,lambda msg,k=k: app.submit(k,msg),depth)
            for k,topic,cls,depth in [('pose','/go2/native/odom',Odometry,16),
                                     ('metadata','/go2/native/status',String,1),
                                     ('voxel',topics['cloud'],PointCloud2,1),
                                     ('scan',topics['deskewed'],PointCloud2,4)]]
    print('ACOUSTIC PREVIEW ONLY', 'TAMAGO' if sock is None else sock.getsockname(), flush=True)
    # Keep taking sensor input while a voxel fit occupies the planner.
    if args.ros2:
        executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(node)
        def spin():
            try:
                executor.spin()
            except rclpy.executors.ExternalShutdownException:
                pass
        thread = threading.Thread(target=spin,daemon=True)
        thread.start()
    due = 0.
    try:
        with (args.output/'acoustic.jsonl').open('w',buffering=1) as log:
            while alive():
                if args.ros2 and not thread.is_alive():
                    if not alive():
                        break
                    raise RuntimeError('ROS subscriptions stopped')
                wait = due-time.monotonic()
                if wait>0:
                    time.sleep(wait)
                    continue
                due = time.monotonic()+.05
                app.consume()
                if sock is None:
                    app.sound.drain()
                else:
                    app.sound.poll(sock,args.peer)
                snap, status = app.plan()
                header = Header(frame_id=snap['frame'],stamp=now())
                view, route = render(snap,status,header,lifetime)
                if not alive():
                    break
                markers.publish(view)
                paths.publish(route)
                status['mono'] = time.monotonic()
                msg = json.dumps(status,allow_nan=False)
                reports.publish(String(data=msg))
                log.write(msg+'\n')
    finally:
        if sock is None:
            app.sound.link.close()
        if args.ros2:
            executor.shutdown()
            thread.join(timeout=1.)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        else:
            for sub in subs:
                sub.unregister()


def main():
    p=argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    p.add_argument('--ros2',action='store_true')
    p.add_argument('--output',required=True,type=Path)
    p.add_argument('--settings',required=True,type=Path)
    p.add_argument('--mic-rotation-file',type=Path)
    p.add_argument('--tamago-fd',type=int)
    p.add_argument('--bind',default='127.0.0.1')
    p.add_argument('--peer',default='127.0.0.1')
    p.add_argument('--port',type=int,default=5005)
    args=p.parse_args()
    if args.tamago_fd is not None:
        return run(args,None,json.loads(args.settings.read_text()))
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind((args.bind,args.port))
        sock.setblocking(False)
        run(args,sock,json.loads(args.settings.read_text()))


if __name__=='__main__':
    main()
