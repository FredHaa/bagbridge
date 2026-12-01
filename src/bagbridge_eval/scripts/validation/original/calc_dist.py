import os
import rospy
import rosbag
import argparse
import numpy as np
from ar_track_alvar_msgs.msg import AlvarMarkers
from geometry_msgs.msg import PoseStamped, TransformStamped
import tf
import tf2_ros
import tf2_geometry_msgs
import matplotlib
import matplotlib.pyplot as plt
matplotlib.rcParams.update({'font.size': 22})
matplotlib.rcParams['figure.figsize'] = 12, 7

def convert_markers(markers):
    ids = []
    pos = []
    for marker in markers.markers:
        if marker.id in [1, 2, 3, 4, 5, 6]:
            marker.pose.header = marker.header
            # pos = tf_buffer.transform(marker.pose, '/marker_1')
            transform = tf_buffer.lookup_transform('marker_5', marker.pose.header.frame_id.strip('/'),
                                                        
                                                        rospy.Time.now(),
                                                        rospy.Duration(0.1))
            pose = tf2_geometry_msgs.do_transform_pose(marker.pose, transform)
            ids.append(marker.id)
            pos.append((pose.pose.position.x, pose.pose.position.y))
    return np.asarray(ids), np.asarray(pos)

def make_static_plot():
    fig, (ax1, ax2) = plt.subplots(1, 2, sharey=True, sharex=True)
    for method, t, dist in zip(methods, time_stamps, dists):
        t = np.asarray(t)
        t -= t[0]
        if t[-1] < 20:
            for id, p_dist in dist.items():
                if method:
                    ax1.plot(t, p_dist, 'C0')
                else:
                    ax2.plot(t, p_dist, 'C1')
    ax1.set_title('CASN')
    ax1.set(xlabel='Time (s)', ylabel='Distance to person (m)')
    ax1.label_outer()
    ax1.hlines(1.2, 0, 20)
    ax1.hlines(0.45, 0, 20)
    ax2.set_title('SNL')
    ax2.set(xlabel='Time (s)', ylabel='Distance to person (m)')
    ax2.label_outer()
    ax2.hlines(1.2, 0, 20)
    ax2.hlines(0.45, 0, 20)
    plt.tight_layout()
    plt.savefig('static_graph.png')

def make_straight_plot():
    fig, (ax1, ax2) = plt.subplots(1, 2, sharey=True, sharex=True)
    for method, t, dist in zip(methods, time_stamps, dists):
        t = np.asarray(t)
        t -= t[0]
        if t[-1] < 10:
            for id, p_dist in dist.items():
                if method:
                    ax1.plot(t, p_dist, 'C0')
                else:
                    ax2.plot(t, p_dist, 'C1')
    ax1.set_title('CASN')
    ax1.set(xlabel='Time (s)', ylabel='Distance to person (m)')
    ax1.label_outer()
    ax1.hlines(1.2, 0, 10)
    ax1.hlines(0.45, 0, 10)
    ax2.set_title('SNL')
    ax2.set(xlabel='Time (s)', ylabel='Distance to person (m)')
    ax2.label_outer()
    ax2.hlines(1.2, 0, 10)
    ax2.hlines(0.45, 0, 10)
    plt.tight_layout()
    plt.savefig('straight_graph.png')

def make_orthogonal_plot():
    fig, (ax1, ax2) = plt.subplots(1, 2, sharey=True, sharex=True)
    for method, t, dist in zip(methods, time_stamps, dists):
        t = np.asarray(t)
        t -= t[0]
        if t[-1] < 7:
            for id, p_dist in dist.items():
                if method:
                    ax1.plot(t, p_dist, 'C0')
                else:
                    ax2.plot(t, p_dist, 'C1')
    ax1.set_title('CASN')
    ax1.set(xlabel='Time (s)', ylabel='Distance to person (m)')
    ax1.label_outer()
    ax1.hlines(1.2, 0, 7)
    ax1.hlines(0.45, 0, 7)
    ax2.set_title('SNL')
    ax2.set(xlabel='Time (s)', ylabel='Distance to person (m)')
    ax2.label_outer()
    ax2.hlines(1.2, 0, 7)
    ax2.hlines(0.45, 0, 7)
    plt.tight_layout()
    plt.savefig('orthogonal_graph.png')

def make_group_plot():
    fig, (ax1, ax2) = plt.subplots(1, 2, sharey=True, sharex=True)
    for method, t, dist in zip(methods, time_stamps, dists):
        t = np.asarray(t)
        t -= t[0]
        if t[-1] < 20:
            for id, p_dist in dist.items():
                if method:
                    if id == 6:
                        color = 'C0'
                    else:
                        color = 'C3'
                    ax1.plot(t, p_dist, color)
                else:
                    if id == 6:
                        color = 'C1'
                    else:
                        color = 'C2'
                    ax2.plot(t, p_dist, color)
    ax1.set_title('CASN')
    ax1.set(xlabel='Time (s)', ylabel='Distance to person (m)')
    ax1.label_outer()
    ax1.hlines(1.2, 0, 20)
    ax1.hlines(0.45, 0, 20)
    ax2.set_title('SNL')
    ax2.set(xlabel='Time (s)', ylabel='Distance to person (m)')
    ax2.label_outer()
    ax2.hlines(1.2, 0, 20)
    ax2.hlines(0.45, 0, 20)
    plt.tight_layout()
    plt.savefig('group_graph.png')

# def make_one_dist_plot():
#     # fig, (ax1, ax2) = plt.subplots(1, 2, sharey=True, sharex=True)
#     for method, t, dist in zip(methods, time_stamps, dists):
#         t = np.asarray(t)
#         t -= t[0]
#         for id, p_dist in dist.items():
#             if method:
#                 plt.plot(t, p_dist, 'r')
#             else:
#                 plt.plot(t, p_dist, 'b')
#     # plt.set_title('Our method')
#     plt.xlabel('Time')
#     plt.ylabel('Distance to person')
#     # ax1.label_outer()
#     plt.hlines(1.2, 0, 15)
#     plt.hlines(0.45, 0, 15)
#     # ax2.set_title('Social navigation layer')
#     # ax2.set(xlabel='Time', ylabel='Distance to person')
#     # ax2.label_outer()
#     # ax2.hlines(1.2, 0, 15)
#     plt.show()

# def make_scatter_plot():
#     fig, (ax1, ax2) = plt.subplots(1, 2, sharey=True, sharex=True)
#     for method, pos, v in zip(methods, trials, velocities):
#         # for id, vel in v.items():
#         #     if id != 2:
#         #         print('ID: {}\tv: {}'.format(id, np.mean(vel)))
#         for id, p in pos.items():
#             p = np.asarray(p)
#             if method:
#                 ax1.plot(p[:, 0], p[:, 1])
#             else:
#                 ax2.plot(p[:, 0], p[:, 1])
#     ax1.set_title('Our method')
#     # ax1.set(xlabel='Time', ylabel='Distance to person')
#     ax1.label_outer()
#     ax2.set_title('Social navigation layer')
#     # ax2.set(xlabel='Time', ylabel='Distance to person')
#     ax2.label_outer()
#     plt.show()

if __name__ == '__main__':
    rospy.init_node('Abe', anonymous=True, log_level=rospy.INFO) 
    parser = argparse.ArgumentParser()
    parser.add_argument('-i', '--input_folder', type=str, required=True, help='Input file')
    args = parser.parse_args()
    tf_buffer = tf2_ros.Buffer(rospy.Duration(1200.0))
    tf_listener = tf2_ros.TransformListener(tf_buffer)
    files = os.listdir(args.input_folder)
    marker_bags = [os.path.join(args.input_folder, file) for file in files if '.bag' in file]
    flag_folders = [file.rstrip('.bag') for file in marker_bags]
    
    trials = []
    methods = []
    time_stamps = []
    dists = []
    velocities = []
    for folder in flag_folders:
        print(folder)
        bags = os.listdir(folder)
        marker_bag = rosbag.Bag(folder + '.bag')
        for bag_file in bags:
            print(bag_file)
            bag = rosbag.Bag(os.path.join(folder, bag_file))
            start_time = bag.get_start_time()
            end_time = bag.get_end_time()
            for topic, msg, _ in bag.read_messages(topics=['/flag']):
                flag = msg.data
            no_data = True
            markers = []
            for topic, msg, t in marker_bag.read_messages(topics=['/ar_track_alvar1']):
                if start_time < t.to_sec() < end_time:
                    no_data = False
                    markers.append(msg)
            if no_data:
                print('Wrong bag: {}\t{}'.format(bag_file, flag))
            else:
                t = []
                v = {}
                p = {}
                d = {}
                min_dist = 10
                ignore_markers = 0
                for marker_set in markers:
                    ids, poss = convert_markers(marker_set)
                    if len(ids) > 1 and 2 in ids:
                        robot_pos = poss[np.argwhere(ids == 2)][0, 0]
                        t.append(marker_set.markers[0].header.stamp.to_sec())
                        for id, pos in zip(ids, poss):
                            if id not in p:
                                p[id] = []
                            p[id].append(pos)
                            if id != 2:
                                if id not in d:
                                    d[id] = []
                                dist = np.linalg.norm(robot_pos - pos)
                                d[id].append(dist)
                        if len(t) > 10:
                            dt = t[-1] - t[-11]
                            for id, pos in p.items():
                                vel = np.linalg.norm(pos[-1] - pos[-11]) / dt
                                if id not in v:
                                    v[id] = []
                                v[id].append(vel)
                time_stamps.append(t)
                methods.append(flag)
                trials.append(p)
                dists.append(d)
                velocities.append(v)

    # make_static_plot()
    # make_straight_plot()
    # make_orthogonal_plot()
    make_group_plot()

    def get_mean_min(trials, start, end):
        intimate = 0
        personal = 0
        dists = []
        for trial in trials[start:end]:
            min_dist = 10
            for person in trial.values():
                for d in person:
                    if d < min_dist:
                        min_dist = d
            if min_dist < 1.2:
                personal += 1
            if min_dist < 0.45:
                intimate += 1
            dists.append(min_dist)

        # print(dists)
        print('min dist: {}\tn: {}'.format(np.mean(dists), end - start))
        print('personal: {}\tintimate: {}'.format(personal, intimate))

    our_trials = np.asarray(trials, dtype=object)[methods]
    our_dists = np.asarray(dists, dtype=object)[methods]
    our_time_stamps = np.asarray(time_stamps, dtype=object)[methods]
    our_vel = np.asarray(velocities, dtype=object)[methods]
    our_v = []
    
    for trial in our_vel:
        for vel in trial.values():
            our_v.append(np.mean(vel[int(len(vel) * 0.25): int(len(vel) * 0.75)]))
    # for trial, t in zip(our_trials, our_time_stamps):
    #     for id, pos in trial.items():
    #         if id != 2:
    #             our_v.append(np.linalg.norm(pos[-1] - pos[0]) / (t[-1] - t[0])) 

    our_v, our_time_stamps, our_trials, our_dists = zip(*sorted(zip(our_v, our_time_stamps, our_trials, our_dists)))

    print(our_v[0:int(len(our_v)*0.34)])
    print('Our: ')
    get_mean_min(our_dists, 0, int(len(our_v)*0.34))
    print('v: {}'.format(np.mean(our_v[0:int(len(our_v)*0.34)])))
    print('')
    
    get_mean_min(our_dists, int(len(our_v)*0.34), int(len(our_v)*0.67))
    print('v: {}'.format(np.mean(our_v[int(len(our_v)*0.34):int(len(our_v)*0.67)])))
    print('')
    
    get_mean_min(our_dists, int(len(our_v)*0.67), len(our_v))
    print('v: {}'.format(np.mean(our_v[int(len(our_v)*0.67):])))
    print('')

    get_mean_min(our_dists, 0, len(our_v))
    print('v: {}'.format(np.mean(our_v)))
    print('')

    their_trials = np.asarray(trials, dtype=object)[np.logical_not(methods)]
    their_dists = np.asarray(dists, dtype=object)[np.logical_not(methods)]
    their_time_stamps = np.asarray(time_stamps, dtype=object)[np.logical_not(methods)]
    their_vel = np.asarray(velocities, dtype=object)[np.logical_not(methods)]
    their_v = []
    
    for trial in their_vel:
        for vel in trial.values():
            their_v.append(np.mean(vel[int(len(vel) * 0.25): int(len(vel) * 0.75)]))
            continue
    # for trial, t in zip(their_trials, their_time_stamps):
    #     for id, pos in trial.items():
    #         if id != 2:
    #             their_v.append(np.linalg.norm(pos[-1] - pos[0]) / (t[-1] - t[0])) 

    their_v, their_time_stamps, their_trials, their_dists = zip(*sorted(zip(their_v, their_time_stamps, their_trials, their_dists)))

    print('Their: ')
    get_mean_min(their_dists, 0, int(len(their_v)*0.34))
    print('v: {}'.format(np.mean(their_v[0:int(len(their_v)*0.34)])))
    print('')
    
    get_mean_min(their_dists, int(len(their_v)*0.34), int(len(their_v)*0.67))
    print('v: {}'.format(np.mean(their_v[int(len(their_v)*0.34):int(len(their_v)*0.67)])))
    print('')
    
    get_mean_min(their_dists, int(len(their_v)*0.67), len(their_v))
    print('v: {}'.format(np.mean(their_v[int(len(their_v)*0.67):])))
    print('')

    get_mean_min(their_dists, 0, len(their_v))
    print('v: {}'.format(np.mean(their_v)))

