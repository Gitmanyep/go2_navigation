"""Bridge existing native Go2 data to local ROS visualization topics."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys
import threading
import time
ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:sys.path.insert(0,str(ROOT))
from native.pointcloud import compact_registered_cloud

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--voxel',action='store_true',help='Read the native App voxel map as a separate display layer')
    parser.add_argument('--no-radar-on',action='store_true',help='Subscribe only; do not send the sensor ON command')
    args=parser.parse_args()
    cfg=json.loads((ROOT/'config/native_lidar.json').read_text())
    sys.path.insert(0,str(ROOT/'vendor/unitree_sdk2_python'))
    sys.path.append(cfg['dds_runtime'])
    import rospy
    from sensor_msgs.msg import PointCloud2,PointField
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PoseStamped,TransformStamped
    from std_msgs.msg import String,Header
    from tf2_msgs.msg import TFMessage
    from visualization_msgs.msg import Marker
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize,ChannelFactory,ChannelPublisher
    from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
    from unitree_sdk2py.idl.nav_msgs.msg.dds_ import Odometry_
    from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import PoseStamped_
    from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
    from native.state_message import LidarState_
    from cyclonedds.internal import InvalidSample
    from cyclonedds.domain import DomainParticipant
    from cyclonedds.sub import DataReader
    from cyclonedds.topic import Topic
    from cyclonedds.qos import Qos,Policy
    from cyclonedds.core import Listener
    rospy.init_node('go2_native_lidar_view')
    ChannelFactoryInitialize(0,cfg['interface'])
    participant=next(v for v in vars(ChannelFactory()).values() if isinstance(v,DomainParticipant))
    qos=Qos(Policy.Reliability.BestEffort,Policy.History.KeepLast(1))
    schema=[
        ('cloud','rt/utlidar/cloud',PointCloud2_,PointCloud2),
        ('cloud_deskewed','rt/utlidar/cloud_deskewed',PointCloud2_,PointCloud2),
        ('height_cloud','rt/utlidar/height_map',PointCloud2_,PointCloud2),
        ('grid_cloud','rt/utlidar/grid_map',PointCloud2_,PointCloud2),
        ('slam_cloud','rt/uslam/cloud_map',PointCloud2_,PointCloud2),
        ('mapping_cloud','rt/uslam/frontend/cloud_world_ds',PointCloud2_,PointCloud2),
        ('mapping_odom','rt/uslam/frontend/odom',Odometry_,Odometry),
        ('localization_cloud','rt/uslam/localization/cloud_world',PointCloud2_,PointCloud2),
        ('localization_odom','rt/uslam/localization/odom',Odometry_,Odometry),
        ('global_path','rt/uslam/navigation/global_path',PointCloud2_,PointCloud2),
        ('odom','rt/utlidar/robot_odom',Odometry_,Odometry),
        ('pose','rt/utlidar/robot_pose',PoseStamped_,PoseStamped),
        ('lidar_state','rt/utlidar/lidar_state',LidarState_,String),
        ('lidar_log','rt/utlidar/server_log',String_,String),
        ('slam_log','rt/uslam/server_log',String_,String)]
    if args.voxel:
        from native.voxel_message import VoxelMapCompressed_
        from native.voxel import decode_message, VoxelFreshness
        from native.voxel_ros import cloud_message
        from native.marker_worker import MarkerWorker
        schema += [('voxel_cloud','rt/utlidar/voxel_map',PointCloud2_,PointCloud2),
                   ('voxel_decoded','rt/utlidar/voxel_map_compressed',VoxelMapCompressed_,PointCloud2)]
        visuals=MarkerWorker('voxel')
        rospy.on_shutdown(visuals.close)
        voxel_clock=VoxelFreshness()
        voxel_header=None
        voxel_resolution=.1
        voxel_active=False
    dds_matches={}
    def voxel_listener(key):
        def matched(reader,event):
            dds_matches[key]=dict(current=event.current_count,total=event.total_count)
        def incompatible(reader,event):
            dds_matches[key+'_incompatible']=dict(total=event.total_count,policy=event.last_policy_id)
        return Listener(on_subscription_matched=matched,on_requested_incompatible_qos=incompatible)
    readers={k:DataReader(participant,Topic(participant,t,d),qos,
                listener=voxel_listener(k) if k in ('voxel_cloud','voxel_decoded') else None)
             for k,t,d,_ in schema}
    pubs={k:rospy.Publisher('/go2/native/'+k,r,queue_size=1) for k,_,_,r in schema}
    raw_deskewed=rospy.Publisher('/go2/native/cloud_deskewed_unfiltered',PointCloud2,queue_size=1)
    status=rospy.Publisher('/go2/native/status',String,queue_size=1,latch=True)
    marker_pub=rospy.Publisher('/go2/native/status_text',Marker,queue_size=1)
    tf_pub=rospy.Publisher('/tf',TFMessage,queue_size=1)
    counts,errors=Counter(),Counter()
    received,details={},{}
    position=[0.,0.,0.]
    def header(h):
        return Header(stamp=rospy.Time(h.stamp.sec,h.stamp.nanosec),frame_id=h.frame_id)
    def pose(out,src):
        for k in ('x','y','z'):setattr(out.position,k,getattr(src.position,k))
        for k in ('x','y','z','w'):setattr(out.orientation,k,getattr(src.orientation,k))
    def convert(k,m):
        if isinstance(m,PointCloud2_):
            if m.width*m.height>1000000 or len(m.data)>32000000:raise ValueError('oversized cloud')
            out=PointCloud2(header=header(m.header),height=m.height,width=m.width,
                is_bigendian=m.is_bigendian,point_step=m.point_step,row_step=m.row_step,
                data=bytes(m.data),is_dense=m.is_dense)
            out.fields=[PointField(name=f.name,offset=f.offset,datatype=f.datatype,count=f.count) for f in m.fields]
            if k!='cloud_deskewed':
                details[k]=dict(points=m.width*m.height,frame=m.header.frame_id,
                                fields=[f.name for f in m.fields])
            return out
        if isinstance(m,PoseStamped_):
            out=PoseStamped(header=header(m.header));pose(out.pose,m.pose)
            return out
        if isinstance(m,Odometry_):
            out=Odometry(header=header(m.header),child_frame_id=m.child_frame_id)
            pose(out.pose.pose,m.pose.pose)
            out.pose.covariance=list(m.pose.covariance)
            out.twist.covariance=list(m.twist.covariance)
            for part in ('linear','angular'):
                for axis in ('x','y','z'):
                    setattr(getattr(out.twist.twist,part),axis,getattr(getattr(m.twist.twist,part),axis))
            p=out.pose.pose.position
            if k=='odom':position[:]=[p.x,p.y,p.z]
            tf=TransformStamped(header=out.header,child_frame_id=out.child_frame_id)
            tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z=position
            tf.transform.rotation=out.pose.pose.orientation
            if k=='odom' and out.child_frame_id and out.child_frame_id!=out.header.frame_id:
                tf_pub.publish(TFMessage([tf]))
            if k!='odom':details[k]=dict(frame=out.header.frame_id,child=out.child_frame_id)
            return out
        if isinstance(m,LidarState_):
            details[k]={f:getattr(m,f) for f in ('firmware_version','software_version','sdk_version','error_state','dirty_percentage',
                'cloud_frequency','cloud_packet_loss_rate','cloud_size','cloud_scan_num','imu_frequency','imu_packet_loss_rate')}
            return String(data=json.dumps(details[k]))
        details[k]=m.data[:2500]
        return String(data=m.data[:10000])
    def publish_voxel(m, started):
        nonlocal voxel_header,voxel_resolution,voxel_active
        points,info=decode_message(m)
        voxel_clock.observe(m.stamp,m.frame_id,started)
        voxel_header=Header(stamp=rospy.Time.from_sec(m.stamp),frame_id=m.frame_id)
        voxel_resolution=m.resolution
        # Send the complete navigation cloud before any display work or disk I/O.
        pubs['voxel_decoded'].publish(cloud_message(points,voxel_header))
        published=time.monotonic()
        voxel_active=True
        stride=max(1,(len(points)+99999)//100000)
        displayed=points[::stride]
        visuals.offer(started,m.frame_id,m.stamp,m.resolution,displayed)
        info.update(receive_monotonic_s=started,display_candidate_voxels=len(displayed),
                    processing_ms=round((published-started)*1000,3),
                    timestamp_alignment_verified=False,initial_transport_latency_verified=False)
        details['voxel_decoded']=info
        voxel_samples.write(json.dumps(info)+'\n')
        wire=dict(stamp=m.stamp,frame_id=m.frame_id,resolution=m.resolution,
                  origin=list(m.origin),width=list(m.width),src_size=m.src_size)
        details['voxel_wire']=dict(wire,compressed_bytes=len(m.data))
        if len(m.data)<=2**21 and not (args.output/'voxel_first_frame.json').exists():
            (args.output/'voxel_first_frame.bin').write_bytes(bytes(m.data))
            (args.output/'voxel_first_frame.json').write_text(json.dumps(wire,indent=2))

    # Each DDS reader has a single owner. Publish odometry and TF even while
    # other channels decode clouds. Hand off only a complete metrics tuple.
    odom_reader=readers.pop('odom')
    odom_stats=(0,None,None,0,None)
    def odometry_loop():
        nonlocal odom_stats
        count,received_at,info,failed,error=odom_stats
        while not rospy.is_shutdown():
            for m in odom_reader.take(1):
                if isinstance(m,InvalidSample):continue
                try:
                    now=time.monotonic()
                    out=convert('odom',m)
                    pubs['odom'].publish(out)
                    count+=1
                    received_at=now
                    info=dict(frame=out.header.frame_id,child=out.child_frame_id)
                except (AttributeError,TypeError,ValueError,OverflowError) as exc:
                    failed+=1
                    error=str(exc)
                odom_stats=(count,received_at,info,failed,error)
            time.sleep(.015)

    # Keep registered scans out of the serial voxel decode / visualisation
    # loop. This reader owns all scan counters and publishes complete snapshots.
    scan_reader=readers.pop('cloud_deskewed')
    scan_stats=(0,None,None,0,None,{})
    def scan_loop():
        nonlocal scan_stats
        count,received_at,info,failed,error,totals=scan_stats
        totals=Counter(totals)
        previous=None
        with (args.output/'deskewed_samples.jsonl').open('w',buffering=1) as log:
            while not rospy.is_shutdown():
                for m in scan_reader.take(1):
                    if isinstance(m,InvalidSample):continue
                    now=time.monotonic()
                    try:
                        raw=convert('cloud_deskewed',m)
                        stamp=raw.header.stamp.to_sec()
                        before=time.monotonic()
                        layout,cleanup=compact_registered_cloud(raw)
                        out=PointCloud2(header=raw.header,fields=raw.fields,
                                        is_bigendian=raw.is_bigendian,**layout)
                        cleanup['processing_ms']=round((time.monotonic()-before)*1000,3)
                        pubs['cloud_deskewed'].publish(out)
                        published=time.monotonic()
                        count+=1
                        received_at=now
                        for key,value in cleanup.items():
                            if key!='processing_ms':totals[key]+=value
                        info=dict(points=out.width*out.height,frame=m.header.frame_id,cleanup=cleanup)
                        sample=dict(source_stamp=stamp,receive_monotonic_s=now,
                                    publish_monotonic_s=published,points=info['points'],
                                    source_gap_ms=round((stamp-previous)*1000,3) if previous else None)
                        previous=stamp
                        if raw_deskewed.get_num_connections():raw_deskewed.publish(raw)
                    except (AttributeError,TypeError,ValueError,OverflowError) as exc:
                        failed+=1
                        error=str(exc)
                        sample=dict(receive_monotonic_s=now,error=error)
                    scan_stats=(count,received_at,info,failed,error,dict(totals))
                    log.write(json.dumps(sample)+'\n')
                time.sleep(.004)

    if cfg['radar_on'] and not args.no_radar_on:
        switch=ChannelPublisher('rt/utlidar/switch',String_);switch.Init()
        time.sleep(.5);switch.Write(String_('ON'))
    args.output.mkdir(parents=True,exist_ok=True)
    voxel_samples=(args.output/'voxel_samples.jsonl').open('a',buffering=1) if args.voxel else None
    odometry=threading.Thread(target=odometry_loop,name='native-odom',daemon=True)
    odometry.start()
    scan_thread=threading.Thread(target=scan_loop,name='native-deskewed',daemon=True)
    scan_thread.start()
    next_report=time.monotonic()
    with (args.output/'status.jsonl').open('a',buffering=1) as log:
        while not rospy.is_shutdown():
            if not odometry.is_alive() and not rospy.is_shutdown():
                raise RuntimeError('odometry_reader_exited')
            if not scan_thread.is_alive() and not rospy.is_shutdown():
                raise RuntimeError('deskewed_reader_exited')
            for k,reader in readers.items():
                for m in reader.take(1):
                    if isinstance(m,InvalidSample):
                        continue
                    try:
                        received_at=time.monotonic()
                        if k=='voxel_decoded':publish_voxel(m,received_at)
                        else:pubs[k].publish(convert(k,m))
                        counts[k]+=1;received[k]=received_at
                    except (AttributeError,TypeError,ValueError,OverflowError) as exc:
                        errors[k]+=1;details[k+'_error']=str(exc)
                        if k=='voxel_decoded':voxel_clock.invalidate(str(exc))
            if args.voxel and voxel_active and not voxel_clock.valid(time.monotonic()):
                pubs['voxel_decoded'].publish(cloud_message([],voxel_header))
                visuals.offer(time.monotonic(),voxel_header.frame_id,voxel_header.stamp.to_sec(),voxel_resolution,None)
                voxel_active=False
            if time.monotonic()>=next_report:
                count,received_at,info,failed,error,cleanup_totals=scan_stats
                if received_at is not None:
                    counts['cloud_deskewed']=count
                    received['cloud_deskewed']=received_at
                    details['cloud_deskewed']=info
                if failed:
                    errors['cloud_deskewed']=failed
                    details['cloud_deskewed_error']=error
                count,received_at,info,failed,error=odom_stats
                if received_at is not None:
                    counts['odom'],received['odom'],details['odom']=count,received_at,info
                if failed:
                    errors['odom'],details['odom_error']=failed,error
                now=time.monotonic()
                ages={k:round(now-v,3) for k,v in received.items()}
                report=dict(source=str(ROOT),sdk=str(ROOT/'vendor/unitree_sdk2_python'),
                    counts=dict(counts),receive_age_s=ages,details=details,errors=dict(errors),
                    cloud_deskewed_cleanup_totals=dict(cleanup_totals),motion_commands_sent=0)
                if args.voxel:
                    report['voxel_display']=dict(valid=voxel_clock.valid(now),
                        worker_alive=visuals.process.is_alive(),queue_drops=visuals.drops,
                        reason=voxel_clock.error or ('receiving' if voxel_clock.valid(now) else 'voxel_timeout'),
                        dds_matches=dict(dds_matches),
                        timestamp_alignment_verified=False,traversability_suitable_for_control=False)
                status.publish(String(data=json.dumps(report)))
                log.write(json.dumps(report)+'\n')
                marker=Marker()
                marker.header=Header(stamp=rospy.Time.now(),frame_id=cfg['fixed_frame'])
                marker.ns='native_status';marker.type=Marker.TEXT_VIEW_FACING
                marker.pose.orientation.w=1.
                marker.pose.position.x,marker.pose.position.y,z=position
                marker.pose.position.z=z+.7
                marker.scale.z=.12
                marker.color.r=marker.color.g=marker.color.a=1.
                marker.text=('Native cloud: waiting for data' if 'cloud' not in ages else
                    'Native cloud: %s pts | received %.1fs ago'%(details['cloud']['points'],ages['cloud']))
                marker.text+='\nNative odometry: '+('receiving' if ages.get('odom',999)<1 else 'waiting')
                if args.voxel:
                    marker.text+='\nApp voxels (height only): '+report['voxel_display']['reason']
                marker_pub.publish(marker)
                for k,age in ages.items():
                    if age>1 and (k.endswith('cloud') or k=='cloud_deskewed'):
                        out=PointCloud2();out.header.frame_id=details.get(k,{}).get('frame',cfg['fixed_frame'])
                        pubs[k].publish(out)
                        if k=='cloud_deskewed' and raw_deskewed.get_num_connections():raw_deskewed.publish(out)
                print(marker.text.replace('\n',' | '),flush=True)
                next_report=now+1
            time.sleep(.015)
if __name__=='__main__':main()
