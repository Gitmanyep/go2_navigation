"""Time-align native odometry without a sensor-specific mapping pipeline."""
import math
import numpy as np
from navigation.core import Pose


def interpolate_pose(poses,stamp,max_skew):
    if not poses:raise ValueError('waiting_for_odometry')
    nearest=min(poses,key=lambda p:abs(p.stamp-stamp));skew=abs(nearest.stamp-stamp)
    if skew>max_skew:raise ValueError('cloud_odometry_skew')
    if skew<1e-8:return nearest,skew,'exact'
    lower=[p for p in poses if p.stamp<stamp];upper=[p for p in poses if p.stamp>stamp]
    if lower and upper:
        a,b=lower[-1],upper[0]
        if max(stamp-a.stamp,b.stamp-stamp)<=max_skew:
            fraction=(stamp-a.stamp)/(b.stamp-a.stamp)
            qa,qb=a.quaternion/np.linalg.norm(a.quaternion),b.quaternion/np.linalg.norm(b.quaternion)
            dot=float(np.dot(qa,qb))
            if dot<0:qb=-qb;dot=-dot
            dot=min(1.,max(-1.,dot))
            if dot>.9995:q=qa+fraction*(qb-qa)
            else:
                theta=math.acos(dot);q=(math.sin((1-fraction)*theta)*qa+math.sin(fraction*theta)*qb)/math.sin(theta)
            q/=np.linalg.norm(q)
            return Pose(stamp,a.position+fraction*(b.position-a.position),q,a.frame),skew,'interpolated'
    return nearest,skew,'nearest'
