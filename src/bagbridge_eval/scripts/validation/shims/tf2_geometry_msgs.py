import numpy as np
from types import SimpleNamespace as NS
from tf import quaternion_matrix

def do_transform_pose(pose, transform):
    """Applies a transform from tf2_ros.Buffer.lookup_transform to a PoseStamped (position only is used)."""
    direction, t = transform
    m = quaternion_matrix(t['q']); m[:3, 3] = t['t']
    if direction == 'inverse':
        m = np.linalg.inv(m)
    p = pose.pose.position
    x, y, z, _ = m.dot([p.x, p.y, p.z, 1.0])
    return NS(pose=NS(position=NS(x=x, y=y, z=z)))
