"""Height, self and horizontal-cell filtering from the C078 single-MID workspace."""
import math
import numpy as np

def unique_first_rows(keys):
    """Same first indices and ascending signed lexicographic order as np.unique(axis=0)."""
    rows=np.ascontiguousarray(keys)
    if rows.ndim!=2 or rows.dtype.kind!='i' or rows.dtype.itemsize not in (4,8):
        return np.unique(rows,axis=0,return_index=True)[1]
    if not len(rows):
        return np.empty(0,dtype=np.intp)
    bits=rows.dtype.itemsize*8
    unsigned=np.dtype("uint"+str(bits))
    biased=rows.view(unsigned)^np.asarray(1<<(bits-1),dtype=unsigned)
    ordered=biased.astype(np.dtype(">u"+str(rows.dtype.itemsize)))
    packed=ordered.view(np.dtype((np.void,rows.dtype.itemsize*rows.shape[1]))).ravel()
    return np.unique(packed,return_index=True)[1]


def geometric_points(points,rotation,translation,*,self_radius,min_height=.06,max_height=2.,min_range=.2,max_range=5.,voxel_size=.025, preserve_height=False):
    p=np.asarray(points,dtype=float).reshape((-1,3));r=np.asarray(rotation,dtype=float);t=np.asarray(translation,dtype=float)
    if r.shape!=(3,3) or t.shape!=(3,) or not np.isfinite(r).all() or not np.isfinite(t).all() or not np.allclose(r.T@r,np.eye(3),atol=1e-6) or abs(np.linalg.det(r)-1)>1e-6:
        raise ValueError('invalid source-time rigid transform')
    limits=[self_radius,min_height,max_height,min_range,max_range,voxel_size]
    if not all(math.isfinite(v)for v in limits) or not(0<self_radius<.5 and 0<min_height<max_height and 0<=min_range<max_range and 0<voxel_size<=.05):
        raise ValueError('invalid geometric filter bounds')
    total=len(p);p=p[np.isfinite(p).all(axis=1)]
    d=np.linalg.norm(p,axis=1);keep=(d>=min_range)&(d<=max_range);p=p[keep]
    base=p@r.T+t;horizontal=np.linalg.norm(base[:,:2],axis=1)
    keep=(base[:,2]>=min_height)&(base[:,2]<=max_height)&(horizontal>self_radius)
    p=p[keep];base=base[keep];horizontal=horizontal[keep]
    # Retain different heights when the costmap stores 3D voxels.
    # The default 2D caller can still keep one return per horizontal cell.
    coordinates = base if preserve_height else base[:,:2]
    cells=np.floor(coordinates/voxel_size).astype(np.int64)
    order=np.argsort(horizontal,kind='stable')
    first=unique_first_rows(cells[order])
    selected=order[first];p=p[selected]
    return p,dict(input_points=total,height_and_self_filtered_points=len(base),output_points=len(p))

