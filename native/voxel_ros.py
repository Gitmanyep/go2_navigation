"""ROS output construction, also exercised offline with ROS message stubs."""
import numpy as np
from native.voxel import height_colors


def cloud_message(points, header):
    from sensor_msgs.msg import PointCloud2, PointField
    xyz = np.asarray(points, dtype='<f4').reshape(-1, 3)
    return PointCloud2(header=header, height=1, width=len(xyz),
                       fields=[PointField(name=n, offset=4*i, datatype=7, count=1)
                               for i, n in enumerate(('x', 'y', 'z'))],
                       is_bigendian=False, point_step=12, row_step=12*len(xyz),
                       data=xyz.tobytes(), is_dense=True)


def voxel_marker(points, header, resolution, valid=True):
    import rospy
    from visualization_msgs.msg import Marker
    from geometry_msgs.msg import Point
    from std_msgs.msg import ColorRGBA
    marker = Marker()
    marker.header = header
    marker.ns = 'native_app_voxels_height_only'
    marker.type = Marker.CUBE_LIST
    marker.action = Marker.ADD if valid else Marker.DELETE
    marker.pose.orientation.w = 1.
    marker.scale.x = marker.scale.y = marker.scale.z = resolution * .96
    marker.color.a = 1.
    marker.lifetime = rospy.Duration(1.)
    if valid:
        marker.points = [Point(*p) for p in points]
        marker.colors = [ColorRGBA(*c, 1.) for c in height_colors(points)]
    return marker
