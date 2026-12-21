"""Dedicated read-only DDS -> ROS bridge for registered Go2 scans."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from native.pointcloud import compact_registered_cloud, ros_cloud


def gap_ms(now, previous):
    return None if previous is None else round((now-previous)*1000, 3)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    cfg = json.loads((ROOT/'config/native_lidar.json').read_text())
    sys.path.insert(0, str(ROOT/'vendor/unitree_sdk2_python'))
    sys.path.append(cfg['dds_runtime'])
    import rospy
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelFactory
    from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
    from cyclonedds.internal import InvalidSample
    from cyclonedds.domain import DomainParticipant
    from cyclonedds.sub import DataReader
    from cyclonedds.topic import Topic
    from cyclonedds.qos import Qos, Policy
    from cyclonedds.core import Listener

    rospy.init_node('go2_deskewed_bridge')
    pub = rospy.Publisher('/go2/native/cloud_deskewed', PointCloud2, queue_size=1)
    raw_pub = rospy.Publisher('/go2/native/cloud_deskewed_unfiltered', PointCloud2, queue_size=1)
    diag = rospy.Publisher('/go2/native/deskewed_status', String, queue_size=1, latch=True)
    ChannelFactoryInitialize(0, cfg['interface'])
    participant = next(v for v in vars(ChannelFactory()).values() if isinstance(v, DomainParticipant))
    wake = threading.Event()
    notification = (0, None)
    dds = dict(lost=0, rejected=0, matches=0, incompatible=0)

    # Never call DDS, log, or decode from a middleware callback. Notification
    # time is an observation of reader readiness, not a hardware RX stamp.
    def available(reader):
        nonlocal notification
        notification = notification[0]+1, time.monotonic()
        wake.set()

    def counter(key, field='total_count'):
        def update(reader, event):
            dds[key] = int(getattr(event, field))
        return update

    listener = Listener(on_data_available=available, on_sample_lost=counter('lost'),
                        on_sample_rejected=counter('rejected'),
                        on_subscription_matched=counter('matches','current_count'),
                        on_requested_incompatible_qos=counter('incompatible'))
    # One latest observation, no replay of queued data with a fresh lease.
    qos = Qos(Policy.Reliability.BestEffort, Policy.History.KeepLast(1))
    reader = DataReader(participant, Topic(participant,'rt/utlidar/cloud_deskewed',PointCloud2_),
                        qos, listener=listener)
    args.output.mkdir(parents=True, exist_ok=True)
    count = failed = invalid = 0
    last_stamp = last_take = last_publish = info = error = None
    totals = Counter()
    next_report = time.monotonic()
    cleared = False
    with (args.output/'deskewed_samples.jsonl').open('w',buffering=1) as log:
        while not rospy.is_shutdown():
            # Bounded fallback also catches notifications coalesced by DDS.
            wake.wait(.015)
            wake.clear()
            sequence, notified = notification
            started = time.monotonic()
            for msg in reader.take(1):
                taken = time.monotonic()
                sample = dict(receive_monotonic_s=taken, take_started_s=started,
                              take_ms=gap_ms(taken,started), take_gap_ms=gap_ms(taken,last_take),
                              notify_monotonic_s=notified, notify_count=sequence, dds=dds.copy(),
                              dds_source_ns=getattr(getattr(msg,'sample_info',None),'source_timestamp',None))
                last_take = taken
                if isinstance(msg,InvalidSample):
                    invalid += 1
                    sample['error'] = 'invalid_dds_sample'
                    log.write(json.dumps(sample)+'\n')
                    continue
                try:
                    raw = ros_cloud(msg)
                    stamp = raw.header.stamp.to_sec()
                    converted = time.monotonic()
                    layout, cleanup = compact_registered_cloud(raw)
                    out = PointCloud2(header=raw.header,fields=raw.fields,
                                      is_bigendian=raw.is_bigendian, **layout)
                    ready = time.monotonic()
                    cleanup['processing_ms'] = gap_ms(ready,converted)
                    pub.publish(out)
                    published = time.monotonic()
                    count += 1
                    info = dict(points=out.width*out.height,frame=raw.header.frame_id,cleanup=cleanup)
                    sample.update(source_stamp=stamp,source_gap_ms=gap_ms(stamp,last_stamp),
                                  processing_ms=gap_ms(published,taken),convert_ms=gap_ms(converted,taken),
                                  cleanup_ms=cleanup['processing_ms'],publish_ms=gap_ms(published,ready),
                                  publish_monotonic_s=published,publish_gap_ms=gap_ms(published,last_publish),
                                  points=info['points'],index=count)
                    last_stamp, last_publish, cleared = stamp, published, False
                    totals.update({k:v for k,v in cleanup.items() if k!='processing_ms'})
                    if raw_pub.get_num_connections():
                        raw_pub.publish(raw)
                except (AttributeError,TypeError,ValueError,OverflowError) as exc:
                    failed += 1
                    error = sample['error'] = str(exc)
                log.write(json.dumps(sample)+'\n')
            now = time.monotonic()
            if now >= next_report:
                diag.publish(String(data=json.dumps(dict(count=count,received_at=last_publish,
                    info=info,failed=failed,error=error,cleanup=totals,dds=dds.copy(),invalid=invalid,
                    notifications=notification[0],report_mono=now))))
                next_report = now+.5
            if last_publish is not None and now-last_publish>1. and not cleared:
                # Clear stale displays. Empty data cannot authorize motion.
                empty = PointCloud2()
                empty.header.frame_id = info['frame']
                pub.publish(empty)
                if raw_pub.get_num_connections():
                    raw_pub.publish(empty)
                cleared = True


if __name__ == '__main__':
    main()
