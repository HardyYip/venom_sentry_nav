"""Run the shared zone decision with the branch's own Gazebo navigation node."""
import json
from pathlib import Path
import sys

import numpy as np
from scipy.ndimage import distance_transform_edt
from control_zone import ControlZoneDecision
from evaluate import Trial as SharedTrial, main, out

sys.path.insert(0, '/tmp/profile')
from candidate_nav import Trial as CandidateNavigation


class CandidateCapture(ControlZoneDecision, CandidateNavigation):
    send_goal = SharedTrial.send_goal
    at_rest = SharedTrial.at_rest

    def __init__(self):
        super().__init__()
        # Candidate backends load their own baseline raster. Verify its occupancy
        # as well as its metric origin before using the common zone calibration.
        from PIL import Image
        import yaml
        from evaluate import case
        layout = Path('/trial/map/map-boundary-margin.yaml')
        meta = yaml.safe_load(layout.read_text())
        image = np.flipud(np.asarray(Image.open(layout.parent/meta['image']).convert('L')))
        probability = (255-image.astype(float))/255
        occupancy = np.where(probability > meta['occupied_thresh'], 100,
                             np.where(probability < meta['free_thresh'], 0, -1))
        if (not np.array_equal(self.base, occupancy) or self.res != meta['resolution'] or
                not np.allclose(self.origin, np.asarray(meta['origin'][:2])-case['start'])):
            raise ValueError('Candidate occupancy map does not match the control-zone map')
        self.zone_clearance = distance_transform_edt(self.base == 0)*self.res
        self.angular_cmd = self.yaw_rate = float('inf')

    def static_clearance(self, xy):
        col, row = np.floor((xy-self.origin)/self.res).astype(int)
        if 0 <= row < self.base.shape[0] and 0 <= col < self.base.shape[1]:
            return float(self.zone_clearance[row, col])
        return 0.

    def set_navigation_goal(self, position):
        super().set_navigation_goal(position)
        if hasattr(self, 'set_edge_goal'):
            self.set_edge_goal(position)

    def pose(self, msg):
        self.yaw_rate = abs(msg.twist.twist.angular.z)
        super().pose(msg)

    def command(self, msg):
        self.angular_cmd = abs(msg.angular.z)
        super().command(msg)

    def save_evidence(self):
        if hasattr(self, 'edge_requests'):
            (out/'edge-requests.json').write_text(json.dumps(self.edge_requests))


if __name__ == '__main__':
    sys.exit(main(CandidateCapture))
