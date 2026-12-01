"""Stand-in for tf.TransformerROS.fromTranslationRotation (same math as tf.transformations)."""
import numpy as np

def quaternion_matrix(q):
    q = np.array(q, dtype=np.float64)
    n = np.dot(q, q)
    if n < np.finfo(float).eps * 4.0:
        return np.identity(4)
    q *= np.sqrt(2.0 / n)
    q = np.outer(q, q)
    return np.array([
        [1.0 - q[1, 1] - q[2, 2], q[0, 1] - q[2, 3], q[0, 2] + q[1, 3], 0.0],
        [q[0, 1] + q[2, 3], 1.0 - q[0, 0] - q[2, 2], q[1, 2] - q[0, 3], 0.0],
        [q[0, 2] - q[1, 3], q[1, 2] + q[0, 3], 1.0 - q[0, 0] - q[1, 1], 0.0],
        [0.0, 0.0, 0.0, 1.0]])

class TransformerROS:
    def fromTranslationRotation(self, t, q):
        m = quaternion_matrix(q)
        m[:3, 3] = t
        return m
