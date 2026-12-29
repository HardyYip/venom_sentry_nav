"""Estimated-scan FOV probes for a bounded forward ground corridor."""
import numpy as np

def ground_probes_visible(rotation_odom_scan,scan_origin,robot_origin,heading):
    if not np.isfinite(rotation_odom_scan).all() or not np.allclose(rotation_odom_scan.T@rotation_odom_scan,np.eye(3),atol=1e-5):return False,[float('nan'),float('nan')]
    c,s=np.cos(heading),np.sin(heading)
    probes=np.array([[c*x-s*y,s*x+c*y,z] for x in [.6,1.,1.5,2.] for y in [-.25,0.,.25] for z in [0.,.1]])+robot_origin
    local=(probes-scan_origin)@rotation_odom_scan
    elevations=np.degrees(np.arctan2(local[:,2],np.linalg.norm(local[:,:2],axis=1)))
    return bool(np.isfinite(elevations).all() and elevations.min()>=-6. and elevations.max()<=51.),[float(elevations.min()),float(elevations.max())]
