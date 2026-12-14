"""Configurable body and head-frame collision envelopes."""
import math
import numpy as np
from scipy import ndimage


class Geometry:
    def __init__(self,cfg):
        self.cfg=cfg
        self.boxes=[]
        self._kernels={}
        for box in cfg['geometry_boxes']:
            lo,hi=np.asarray(box['minimum'],float),np.asarray(box['maximum'],float)
            if lo.shape!=(3,) or hi.shape!=(3,) or not np.isfinite([lo,hi]).all() or np.any(hi<=lo):
                raise ValueError('invalid_geometry_box')
            self.boxes.append((box['name'],lo,hi))

    def collision(self,points,position,rotation,margin=None):
        if not len(points):return None
        p=(np.asarray(points)-position)@rotation
        m=self.cfg['geometry_margin_m'] if margin is None else margin
        for name,lo,hi in self.boxes:
            if np.any(np.all((p>=lo-m)&(p<=hi+m),axis=1)):
                return name
        return None

    def footprint_unknown(self,unknown_xy,position,yaw,res):
        if not len(unknown_xy):return False
        c,s=math.cos(yaw),math.sin(yaw)
        local=(unknown_xy-np.asarray(position)[:2])@np.array([[c,-s],[s,c]])
        margin=self.cfg['geometry_margin_m']+res*math.sqrt(.5)
        return any(np.any(np.all((local>=lo[:2]-margin)&(local<=hi[:2]+margin),axis=1)) for _,lo,hi in self.boxes)

    def kernel(self,lo,hi,angle,res):
        key=(tuple(lo),tuple(hi),angle,res)
        if key in self._kernels:return self._kernels[key]
        radius=int(math.ceil(max(np.linalg.norm(lo[:2]),np.linalg.norm(hi[:2]))/res))+2
        yy,xx=np.mgrid[-radius:radius+1,-radius:radius+1]
        # Test cell centres with half a cell diagonal of conservative padding.
        x=(xx*math.cos(angle)+yy*math.sin(angle))*res
        y=(-xx*math.sin(angle)+yy*math.cos(angle))*res
        margin=self.cfg['geometry_margin_m']+res*math.sqrt(.5)
        kernel=((x>=lo[0]-margin)&(x<=hi[0]+margin)&(y>=lo[1]-margin)&(y<=hi[1]+margin)).astype(np.int16)
        self._kernels[key]=kernel
        return kernel

    def heading_masks(self,terrain,res):
        masks=[]
        low,high=terrain['obstacle_low'],terrain['obstacle_high']
        for i in range(16):
            angle=i*math.pi/8
            blocked=terrain['blocked'].copy()
            for _,lo,hi in self.boxes:
                base=self.cfg['body_reference_height_m']
                source=((low<=base+hi[2]+self.cfg['geometry_margin_m'])&(high>=base+lo[2]-self.cfg['geometry_margin_m']))
                if 'known' in terrain:source|=~terrain['known']
                if not source.any():continue
                kernel=self.kernel(lo,hi,angle,res)
                blocked|=ndimage.correlate(source.astype(np.int16),kernel,mode='constant',cval=0)>0
            masks.append(blocked)
        return masks
