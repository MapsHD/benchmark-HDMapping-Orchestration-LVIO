#!/usr/bin/env python
"""LVIO benchmark input adapter for CLIC (see algorithms/CLIC/NOTES.md).

CLIC's offline mode (mode: 1, every shipped config) reads the bag itself and
  - accepts only sensor_msgs/Image on its image topic (msg_manager.cpp SpinBagOnce); the common bag holds
    only sensor_msgs/CompressedImage, which CLIC would silently skip;
  - assumes the IMU acceleration in m/s^2 (gravity fixed to (0, 0, gravity_mag), no normalisation); the
    Livox IMU of BUNKER is in g.

This script writes a bag with only the topics CLIC reads:
  --copy TOPIC        copied unchanged (the LiDAR), repeatable
  --imu TOPIC         copied; linear_acceleration multiplied by --imu-scale (1 = unchanged)
  --image TOPIC       a CompressedImage topic, decoded to a mono8 sensor_msgs/Image (CLIC's tracker
                      converts every image to MONO8 itself) and written on the same name without
                      '/compressed'
Headers, stamps and bag times are kept. The output is written to <output>.partial and renamed on success.

Runs inside the clic_melodic image (Python 2.7, rosbag, OpenCV 3.2); also Python 3 compatible.
"""
from __future__ import print_function

import argparse
import os
import sys
import time

import cv2
import numpy as np
import rosbag
from sensor_msgs.msg import Image


def image_out_topic(topic):
    suffix = '/compressed'
    return topic[:-len(suffix)] if topic.endswith(suffix) else topic + '/raw'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('input')
    ap.add_argument('output')
    ap.add_argument('--copy', action='append', default=[], metavar='TOPIC')
    ap.add_argument('--imu', required=True, metavar='TOPIC')
    ap.add_argument('--imu-scale', type=float, default=1.0)
    ap.add_argument('--image', required=True, metavar='TOPIC')
    a = ap.parse_args()

    topics = a.copy + [a.imu, a.image]
    image_out = image_out_topic(a.image)
    t0 = time.time()
    with rosbag.Bag(a.input) as bag_in:
        info = bag_in.get_type_and_topic_info().topics
        missing = [t for t in topics if t not in info]
        if missing:
            sys.exit('clic_input_bag: topics not in %s: %s' % (a.input, ' '.join(missing)))
        if info[a.image].msg_type != 'sensor_msgs/CompressedImage':
            sys.exit('clic_input_bag: %s is %s, not sensor_msgs/CompressedImage' % (a.image, info[a.image].msg_type))
        if info[a.imu].msg_type != 'sensor_msgs/Imu':
            sys.exit('clic_input_bag: %s is %s, not sensor_msgs/Imu' % (a.imu, info[a.imu].msg_type))
        print('clic_input_bag: %s -> %s' % (a.input, a.output))
        print('  copy: %s' % ' '.join(a.copy))
        print('  imu:  %s (acceleration x %g)' % (a.imu, a.imu_scale))
        print('  image: %s -> %s (mono8)' % (a.image, image_out))
        sys.stdout.flush()

        start, end = bag_in.get_start_time(), bag_in.get_end_time()
        partial = a.output + '.partial'
        counts = dict((t, 0) for t in topics)
        last_report = t0
        with rosbag.Bag(partial, 'w') as bag_out:
            for topic, raw, t in bag_in.read_messages(topics=topics, raw=True):
                counts[topic] += 1
                if topic == a.image:
                    msg = raw[-1]()
                    msg.deserialize(raw[1])
                    img = cv2.imdecode(np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
                    if img is None:
                        sys.exit('clic_input_bag: cannot decode %s at %.3f' % (topic, msg.header.stamp.to_sec()))
                    out = Image()
                    out.header = msg.header
                    out.height, out.width = img.shape
                    out.encoding = 'mono8'
                    out.is_bigendian = 0
                    out.step = out.width
                    out.data = img.tobytes()
                    bag_out.write(image_out, out, t)
                elif topic == a.imu and a.imu_scale != 1.0:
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
    print('clic_input_bag: done in %.0f s: %s' % (time.time() - t0,
                                                ', '.join('%s %d' % (t, counts[t]) for t in topics)))


if __name__ == '__main__':
    main()
