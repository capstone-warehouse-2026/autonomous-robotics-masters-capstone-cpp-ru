#!/usr/bin/env python3
"""Project fleet telemetry into standard RViz displays without merging robot TF trees."""
import sys

import rclpy
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from capstone_fleet_interfaces.msg import FleetPlan


class FleetRvizRelay(Node):
    def __init__(self, robots):
        super().__init__('fleet_rviz_relay')
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        static_tf = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.buffers = {robot: Buffer(node=self) for robot in robots}
        self.paths = {}
        self.maps = {}
        self.pending = {}
        for robot in robots:
            self.paths[robot] = self.create_publisher(Path, f'/fleet/viz/{robot}/path', retained)
            self.maps[robot] = self.create_publisher(
                OccupancyGrid, f'/fleet/viz/{robot}/obstacles', 1)
            buffer = self.buffers[robot]
            self.create_subscription(
                TFMessage, f'/{robot}/tf',
                lambda msg, b=buffer: self.feed_tf(msg, b.set_transform), 100)
            self.create_subscription(
                TFMessage, f'/{robot}/tf_static',
                lambda msg, b=buffer: self.feed_tf(msg, b.set_transform_static), static_tf)
            self.create_subscription(
                OccupancyGrid, f'/{robot}/perception/obstacles',
                lambda msg, name=robot: self.pending.__setitem__(name, msg), 1)
        self.create_subscription(FleetPlan, '/fleet/plan', self.on_plan, retained)
        self.create_timer(0.1, self.publish_maps)

    @staticmethod
    def feed_tf(message, register):
        for transform in message.transforms:
            register(transform, 'fleet_rviz_relay')

    def on_plan(self, message):
        paths = {plan.robot_id: plan.resolved for plan in message.robots} if message.valid else {}
        for robot, publisher in self.paths.items():
            path = paths.get(robot)
            if path is None:
                path = Path(header=message.header)
            publisher.publish(path)

    def publish_maps(self):
        for robot, msg in list(self.pending.items()):
            if msg.header.frame_id != 'map':
                try:
                    transform = self.buffers[robot].lookup_transform(
                        'map', msg.header.frame_id, Time.from_msg(msg.header.stamp))
                except TransformException:
                    continue
                msg.info.origin = do_transform_pose(msg.info.origin, transform)
                msg.header.frame_id = 'map'
            self.maps[robot].publish(msg)
            del self.pending[robot]


def main():
    rclpy.init(args=sys.argv[1:])
    robots = rclpy.utilities.remove_ros_args(args=sys.argv)[1:]
    relay = FleetRvizRelay(robots)
    try:
        rclpy.spin(relay)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        relay.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
