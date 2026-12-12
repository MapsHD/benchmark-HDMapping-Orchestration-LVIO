#!/usr/bin/env python3
"""LVIO benchmark input adapter for RI-LIO: Ouster 16-bit reflectivity -> 8 bit (see ../NOTES.md).

RI-LIO builds its reflectivity image as uint8 (preprocess.cpp: `ref_img.at<uint8_t>(v, u) = pt.reflectivity`),
made for Ouster firmware 2.x, whose calibrated reflectivity fits in 8 bits. The Newer College Ouster runs
firmware 1.14: its reflectivity is a 16-bit value (quad-easy: median 8019, 97.8 % above 255). Cast to uint8, it
keeps the low byte, so the image is noise, and the map (which keeps the full value) no longer matches it.

This node rewrites the reflectivity field to `value >> 8`, the plain 16 -> 8-bit conversion. Nothing else changes:
not the point order (RI-LIO destaggers by itself), not the other fields, not the header or the layout.
It stops the run if the cloud has no UINT16 reflectivity field, so it never passes a cloud on unchanged.
"""
import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2, PointField


def main():
    rospy.init_node('lvio_ouster_reflectivity8')
    pub = rospy.Publisher('points_out', PointCloud2, queue_size=10)

    def callback(msg):
        field = next((f for f in msg.fields if f.name == 'reflectivity'), None)
        if field is None or field.datatype != PointField.UINT16 or field.count != 1 or msg.is_bigendian:
            rospy.logfatal('lvio_ouster_reflectivity8: expected one little-endian UINT16 reflectivity field, got %s',
                           [(f.name, f.datatype, f.count) for f in msg.fields])
            rospy.signal_shutdown('unexpected point layout')
            return
        points = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, msg.point_step).copy()
        off = field.offset
        refl = points[:, off:off + 2].copy().view('<u2')
        points[:, off:off + 2] = (refl >> 8).view(np.uint8)
        pub.publish(PointCloud2(header=msg.header, height=msg.height, width=msg.width, fields=msg.fields,
                                is_bigendian=msg.is_bigendian, point_step=msg.point_step, row_step=msg.row_step,
                                data=points.tobytes(), is_dense=msg.is_dense))

    rospy.Subscriber('points_in', PointCloud2, callback, queue_size=10, buff_size=2 ** 26, tcp_nodelay=True)
    rospy.spin()


if __name__ == '__main__':
    main()
