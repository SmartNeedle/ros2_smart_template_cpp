#!/usr/bin/env python3
"""Broadcasts the robot's registration as the static transform world -> base_link.

world is the scanner's RAS frame (meters). The transform is identity until a registration
arrives on /world_pose (geometry_msgs/TransformStamped, e.g. from 3D Slicer), and each new
registration replaces it, so the robot can be registered again without a restart. Everything
that shows or uses the robot in world (Slicer, RViz, trajcontrol) follows it through TF.

This node is the only publisher of world -> base_link. It publishes on /tf_static with its own
transient-local publisher, rather than tf2_ros.StaticTransformBroadcaster, which keeps the
first transform it was given for a child frame and ignores later ones.
"""

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from tf2_msgs.msg import TFMessage

WORLD_FRAME = 'world'
BASE_FRAME = 'base_link'


class WorldPoseListener(Node):
    def __init__(self):
        super().__init__('world_pose_listener')
        # As tf2_ros' static broadcasters: listeners that start later receive the latest transform
        static_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
        self.publisher = self.create_publisher(TFMessage, '/tf_static', static_qos)
        self.subscription = self.create_subscription(TransformStamped, '/world_pose', self.pose_callback, 10)

        identity = TransformStamped()
        identity.transform.rotation.w = 1.0
        self.broadcast(identity)
        self.get_logger().info(f'{WORLD_FRAME} -> {BASE_FRAME} is identity until a registration arrives on /world_pose')

    def broadcast(self, transform):
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = WORLD_FRAME
        transform.child_frame_id = BASE_FRAME
        self.publisher.publish(TFMessage(transforms=[transform]))

    def pose_callback(self, msg):
        self.broadcast(msg)
        t, r = msg.transform.translation, msg.transform.rotation
        self.get_logger().info(
            f'Registration: {WORLD_FRAME} -> {BASE_FRAME} translation ({t.x:.4f}, {t.y:.4f}, {t.z:.4f}) m, '
            f'rotation (x {r.x:.4f}, y {r.y:.4f}, z {r.z:.4f}, w {r.w:.4f})')


def main():
    rclpy.init()
    try:
        rclpy.spin(WorldPoseListener())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl+C or launch stopping it
    # Launch may interrupt it again while it shuts down (e.g. a stop sent to its process group too)
    try:
        rclpy.try_shutdown()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
