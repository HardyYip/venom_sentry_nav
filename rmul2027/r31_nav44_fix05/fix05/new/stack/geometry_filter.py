"""Source-time chassis geometry and raw MID360 evidence flags."""
import math
import numpy as np

HIT, FREE, NEAR, PROTECT, NO_RETURN, WEAK_NEAR, UPPER_RETURN = 1, 2, 4, 8, 16, 32, 64


def inside_cylinder(points, cylinder):
    """Filter endpoints in base_link. The emitting origin itself is inside."""
    r = float(cylinder['radius_m'])
    lo, hi = float(cylinder['min_z_m']), float(cylinder['max_z_m'])
    if not all(map(math.isfinite, (r, lo, hi))) or r <= 0 or lo >= hi:
        raise ValueError('invalid self cylinder')
    x, y, z = points.T
    return (x*x + y*y <= r*r) & (z >= lo) & (z <= hi)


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
