import os
import rospy
import rosbag
import argparse
import motmetrics as mm
import numpy as np
from object_msgs.msg import Objects
from ar_track_alvar_msgs.msg import AlvarMarkers
from geometry_msgs.msg import PoseStamped
import tf

T_mc = np.asarray([[  0.34304773,   0.92048632,  -0.18714485, -12.70359055],
                    [ -0.08241852,  -0.16896984,  -0.98216922,   3.70653843],
                    [ -0.93569516,   0.35235513,   0.0179004,   11.71888452],
                    [  0,           0,           0,           1        ]])


def not_oob(pos):
    if pos[0] > -1 or pos[0] < -12 or pos[1] < 0 or pos[1] > 4.5 or pos[2] > 3:
        # return True
        return False
    return True

def convert_markers(markers):
    ids = []
    pos = []
    for marker in markers.markers:
        if marker.id in [0, 2]:
            t = marker.pose.pose.position
            r = marker.pose.pose.orientation
            T = transformer.fromTranslationRotation((t.x, t.y, t.z), (r.x, r.y, r.z, r.w))
            T = T_mc.dot(T)
            if not_oob(T[:3, 3]):
                ids.append(marker.id)
                pos.append((T[0, 3], T[1, 3]))
    return ids, pos

def convert_objects(objects):
    ids = []
    pos = []
    for obj in objects.objects:
        obj_pos = obj.poses[0].pose.position
        # print(obj_pos)
        if not_oob([obj_pos.x, obj_pos.y, obj_pos.z]):
            ids.append(obj.id)
            pos.append((obj_pos.x, obj_pos.y))
    return ids, pos

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('-i', '--input_folder', type=str, required=True, help='Input file')
    args = parser.parse_args()
    files = os.listdir(args.input_folder)
    files = sorted([os.path.join(args.input_folder, file) for file in files])

    marker_topic = '/ar_pose_marker'
    tracker_topic = '/object_tracker/objects'

    # total_acc = mm.MOTAccumulator(auto_id=True)
    names = []
    trials = []
    transformer = tf.TransformerROS()

    pos_pairs = {}
    for file in files:
        names.append(os.path.basename(file))
        bag = rosbag.Bag(file)
        trial_acc = mm.MOTAccumulator(auto_id=True)
        for topic, msg, _ in bag.read_messages(topics=[marker_topic, tracker_topic]):
            if topic == marker_topic:
                marker_id, marker_pos = convert_markers(msg)
                # print(marker_pos)
                pos_pairs['marker'] = marker_pos
            elif topic == tracker_topic:
                obj_id, obj_pos = convert_objects(msg)
                # print(obj_pos)
                pos_pairs['obj'] = obj_pos
            if 'marker' in pos_pairs and 'obj' in pos_pairs:
                dists = []
                for i in range(len(pos_pairs['marker'])):
                    gt = pos_pairs['marker'][i]
                    dist = []
                    for j in range(len(pos_pairs['obj'])):
                        det = pos_pairs['obj'][j]
                        dist.append(np.linalg.norm((gt[0] - det[0], gt[1] - det[1])))
                    dists.append(dist)
                trial_acc.update(marker_id, obj_id, dists)
                pos_pairs = {}
        trials.append(trial_acc)
    
    # names.append('total')
    # trials.append(total_acc)
    mh = mm.metrics.create()
    summary = mh.compute_many(trials, metrics=['num_frames', 'num_switches', 'num_misses', 'num_false_positives', 'num_unique_objects', 'mostly_tracked', 'num_fragmentations', 'motp', 'mota'], names=names, generate_overall=True)
    print(summary)