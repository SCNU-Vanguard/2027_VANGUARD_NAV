#!/usr/bin/env python3
"""Check original map identity and live obstacle preservation in the tunnel."""
import argparse
import json
from pathlib import Path
import time
import numpy as np
from PIL import Image
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.msg import Costmap
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py.point_cloud2 import create_cloud
from std_msgs.msg import Header


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--map', required=True)
    parser.add_argument('--output', required=True)
    args, ros = parser.parse_known_args()
    rclpy.init(args=ros)
    n = Node('check_tunnel_layer', parameter_overrides=[Parameter('use_sim_time', value=True)])
    state = {}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    n.create_subscription(OccupancyGrid, 'map', lambda m: state.update(map=m), qos)
    n.create_subscription(Costmap, 'global_costmap/costmap_raw', lambda m: state.update(costmap=m), 1)
    publisher = n.create_publisher(PointCloud2,
                                   'terrain_map_ext', 10)
    def pump(duration):
        end = time.monotonic()+duration
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=.02)
    def cost(x, y):
        m = state['costmap'];meta = m.metadata
        ix = int((x-meta.origin.position.x)/meta.resolution)
        iy = int((y-meta.origin.position.y)/meta.resolution)
        return m.data[iy*meta.size_x+ix]
    try:
        pump(4)
        assert 'map' in state and 'costmap' in state, 'Map unavailable'
        original = np.flipud(np.array(Image.open(args.map)))
        expected = np.where(original < 89, 100, np.where(original > 191, 0, -1)).astype(int)
        actual = np.array(state['map'].data).reshape(expected.shape)
        assert np.array_equal(actual, expected), 'Published /map differs from original PGM'
        before = cost(13.15,13.5)
        assert before < 253, f'Tunnel blocked: {before}'
        # The same input as live terrain perception, in map frame. The point
        # is within the robot's collision height, so it must remain lethal.
        fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
                  for i,k in enumerate(['x','y','z','intensity'])]
        observed = []
        end = time.monotonic()+4
        while time.monotonic() < end:
            header = Header(frame_id='map', stamp=n.get_clock().now().to_msg())
            points = [(x,y,.15,.4) for x in [13.125,13.15,13.175]
                      for y in [13.475,13.5,13.525]]
            publisher.publish(create_cloud(header, fields, points))
            pump(.05)
            observed.append(cost(13.15,13.5))
        assert max(observed) == 254, f'Live obstacle was erased: {observed}'
        pump(3)
        result = {'passed': True, 'original_map_preserved': True,
                  'tunnel_before_cost':before, 'injected_obstacle_cost':max(observed),
                  'after_obstacle_expires_cost':cost(13.15,13.5)}
        Path(args.output).write_text(json.dumps(result,indent=2))
        print(json.dumps(result))
    finally:
        n.destroy_node();rclpy.shutdown()


if __name__ == '__main__':
    main()
