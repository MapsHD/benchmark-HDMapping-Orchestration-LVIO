#!/usr/bin/env python3
"""LVIO benchmark input adapter for MINS (see algorithms/MINS/NOTES.md).

MINS's ROS 1 `bag` node reads the bag file itself, so no relay node can change a topic on the way, and it
assumes the IMU acceleration in m/s^2 (gravity_mag 9.81). The Livox IMU of BUNKER is in g.

This script writes a bag with only the topics MINS reads:
  --copy TOPIC        copied unchanged (LiDAR, camera), repeatable
  --imu TOPIC         copied, linear_acceleration multiplied by --imu-scale
Headers, stamps and bag times are kept. The output is written to <output>.partial and renamed on success.

Runs inside the mins_noetic image (Python 3, rosbag).
"""
import argparse
import os
import sys
import time

import rosbag


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('input')
    ap.add_argument('output')
    ap.add_argument('--copy', action='append', default=[], metavar='TOPIC')
    ap.add_argument('--imu', required=True, metavar='TOPIC')
    ap.add_argument('--imu-scale', type=float, required=True)
    a = ap.parse_args()

    topics = a.copy + [a.imu]
    t0 = time.time()
    with rosbag.Bag(a.input) as bag_in:
        info = bag_in.get_type_and_topic_info().topics
        missing = [t for t in topics if t not in info]
        if missing:
            sys.exit('mins_input_bag: topics not in %s: %s' % (a.input, ' '.join(missing)))
        if info[a.imu].msg_type != 'sensor_msgs/Imu':
            sys.exit('mins_input_bag: %s is %s, not sensor_msgs/Imu' % (a.imu, info[a.imu].msg_type))
        print('mins_input_bag: %s -> %s' % (a.input, a.output))
        print('  copy: %s' % ' '.join(a.copy))
        print('  imu:  %s (acceleration x %g)' % (a.imu, a.imu_scale))
        sys.stdout.flush()

        start, end = bag_in.get_start_time(), bag_in.get_end_time()
        partial = a.output + '.partial'
        counts = dict((t, 0) for t in topics)
        last_report = t0
        with rosbag.Bag(partial, 'w') as bag_out:
            for topic, raw, t in bag_in.read_messages(topics=topics, raw=True):
                counts[topic] += 1
                if topic == a.imu:
                    msg = raw[-1]()
                    msg.deserialize(raw[1])
                    acc = msg.linear_acceleration
                    acc.x *= a.imu_scale
                    acc.y *= a.imu_scale
                    acc.z *= a.imu_scale
                    bag_out.write(topic, msg, t)
                else:
                    bag_out.write(topic, raw, t, raw=True)
                now = time.time()
                if now - last_report > 30:
                    last_report = now
                    print('  %.0f / %.0f s of the bag (%.0f s elapsed)' % (t.to_sec() - start, end - start, now - t0))
                    sys.stdout.flush()
    os.rename(partial, a.output)
    print('mins_input_bag: done in %.0f s: %s' % (time.time() - t0,
                                                ', '.join('%s %d' % (t, counts[t]) for t in topics)))


if __name__ == '__main__':
    main()
