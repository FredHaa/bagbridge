import rospy
import rosbag
import argparse
import os
import numpy as np
import tf2_ros
from geometry_msgs.msg import TransformStamped
from ar_track_alvar_msgs.msg import AlvarMarkers

# Q is a Nx4 numpy matrix and contains the quaternions to average in the rows.
# The quaternions are arranged as (w,x,y,z), with w being the scalar
# The result will be the average quaternion of the input. Note that the signs
# of the output quaternion can be reversed, since q and -q describe the same orientation
def averageQuaternions(Q):
    # Number of quaternions to average
    Q = np.asarray(Q)
    M = Q.shape[0]
    A = np.zeros(shape=(4,4))

    for i in range(0,M):
        q = Q[i,:]
        # multiply q with its transposed version q' and add A
        A = np.outer(q,q) + A

    # scale
    A = (1.0/M)*A
    # compute eigenvalues and -vectors
    eigenValues, eigenVectors = np.linalg.eig(A)
    # Sort by largest eigenvalue
    eigenVectors = eigenVectors[:,eigenValues.argsort()[::-1]]
    # return the real part of the largest eigenvector (has only real part)
    return np.real(eigenVectors[:,0].ravel())

def get_tf(pos, q, child_frame, frame):
    T = TransformStamped()
    T.header.stamp = rospy.Time.now()
    T.header.frame_id = frame
    T.child_frame_id = child_frame
    T.transform.translation.x = pos[0]
    T.transform.translation.y = pos[1]
    T.transform.translation.z = pos[2]
    T.transform.rotation.x = q[0]
    T.transform.rotation.y = q[1]
    T.transform.rotation.z = q[2]
    T.transform.rotation.w = q[3]
    return T

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument('-i', '--input_file', type=str, required=True, help='Input file')
    args = parser.parse_args()
    rospy.init_node('my_static_tf2_broadcaster')
    translations = {}
    quaternions = {}
    bag = rosbag.Bag(args.input_file)
    for _, msg, _ in bag.read_messages(topics=['/ar_track_alvar1']):
        for marker in msg.markers:
            if marker.id not in translations:
                translations[marker.id] = []
                quaternions[marker.id] = []
            # if marker.id == 3 or marker.id == 1:
            t = marker.pose.pose.position
            translations[marker.id].append([t.x, t.y, t.z])
            q = marker.pose.pose.orientation
            quaternions[marker.id].append([q.x, q.y, q.z, q.w])
    broadcaster = tf2_ros.StaticTransformBroadcaster()
    transforms = []
    for id, pos in translations.items():
        print(id)
        if id in [5]:
            pos = np.mean(pos, axis=0)
            quat = averageQuaternions(quaternions[id])
            transforms.append(get_tf(pos, quat, '/marker_{}'.format(id), '/camera1_link'))
    
    broadcaster.sendTransform(transforms)
    rospy.spin()