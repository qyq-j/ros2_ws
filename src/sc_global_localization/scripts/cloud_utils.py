#!/usr/bin/env python3
"""Publish map + query clouds for RViz inspection (gray = map, orange = aligned query, blue = raw query)."""
import argparse
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


def load_pcd(path):
    with open(path, 'rb') as f:
        meta = {}
        while True:
            line = f.readline()
            if not line:
                raise ValueError('bad pcd ' + path)
            parts = line.decode(errors='ignore').split()
            if parts:
                meta[parts[0]] = parts[1:]
            if line.startswith(b'DATA '):
                offset = f.tell()
                break
        n = int(meta['POINTS'][0])
        nf = len(meta['FIELDS'])
        data = f.read()
    return np.frombuffer(data, dtype='<f4', count=n * nf).reshape(n, nf)[:, :3]


def make_msg(xyz, rgb, frame, stamp):
    r, g, b = rgb
    packed = np.array([(r << 16) | (g << 8) | b], dtype=np.uint32)
    rgb_f = np.repeat(packed.view(np.float32), len(xyz))
    arr = np.empty((len(xyz), 4), dtype=np.float32)
    arr[:, :3] = xyz
    arr[:, 3] = rgb_f
    fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
              for i, n in enumerate(('x', 'y', 'z', 'rgb'))]
    msg = PointCloud2()
    msg.header = Header()
    msg.header.stamp = stamp
    msg.header.frame_id = frame
    msg.height = 1
    msg.width = len(arr)
    msg.fields = fields
    msg.is_bigendian = False
    msg.point_step = 16
    msg.row_step = 16 * len(arr)
    msg.is_dense = True
    msg.data = arr.tobytes()
    return msg

